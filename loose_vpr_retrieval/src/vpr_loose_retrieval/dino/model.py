"""Build-time DINO key encoder. Online inference is TensorRT only."""
import hashlib
import json
import math
from pathlib import Path

import torch
from torch import nn
from torch.nn import functional as F

from .. import dino_weights_directory

SPEC = dict(model='dino_vits8', image_size=224, patch_size=8, stride=4,
            layer=9, facet='key', layout='head_then_channel', dimension=384,
            preprocessing='rgb-letterbox-lanczos-imagenet-mask-full-patch-v1')


def file_sha256(path):
    digest = hashlib.sha256()
    with open(path, 'rb') as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b''):
            digest.update(chunk)
    return digest.hexdigest()


def encoder_id(checkpoint):
    semantic = dict(spec=SPEC, weights_sha256=file_sha256(checkpoint))
    return hashlib.sha256(json.dumps(semantic, sort_keys=True).encode()).hexdigest()


class EncoderBlock(nn.Module):
    def __init__(self, block):
        super().__init__()
        self.norm1, self.norm2 = block.norm1, block.norm2
        self.qkv, self.proj, self.mlp = block.attn.qkv, block.attn.proj, block.mlp
        self.heads = block.attn.num_heads
        self.scale = block.attn.scale

    def forward(self, tokens):
        batch, length, channels = tokens.shape
        qkv = self.qkv(self.norm1(tokens)).reshape(
            batch, length, 3, self.heads, channels // self.heads).permute(2, 0, 3, 1, 4)
        q, k, v = qkv[0], qkv[1], qkv[2]
        # Explicit attention exports to ONNX/TensorRT without Python hooks.
        attention = ((q * self.scale) @ k.transpose(-2, -1)).softmax(dim=-1)
        attended = (attention @ v).transpose(1, 2).reshape(batch, length, channels)
        tokens = tokens + self.proj(attended)
        return tokens + self.mlp(self.norm2(tokens))


class DinoKeyEncoder(nn.Module):
    """Stop at block 9's key projection; later blocks cannot affect the output."""
    def __init__(self, model):
        super().__init__()
        self.patch = model.patch_embed.proj
        self.patch.stride = (SPEC['stride'], SPEC['stride'])
        patch_count = 1 + (SPEC['image_size'] - SPEC['patch_size']) // SPEC['stride']
        # Same bicubic positional interpolation used by the original extractor.
        positions = model.pos_embed[:, 1:]
        source_side = int(math.sqrt(positions.shape[1]))
        positions = F.interpolate(
            positions.reshape(1, source_side, source_side, -1).permute(0, 3, 1, 2),
            scale_factor=((patch_count + .1) / source_side,) * 2,
            mode='bicubic', align_corners=False)
        positions = torch.cat((model.pos_embed[:, :1],
                               positions.flatten(2).transpose(1, 2)), dim=1)
        self.register_buffer('positions', positions.detach().clone())
        self.register_buffer('cls_token', model.cls_token.detach().clone())
        self.blocks = nn.ModuleList([EncoderBlock(block) for block in model.blocks[:SPEC['layer']]])
        final = model.blocks[SPEC['layer']]
        self.norm = final.norm1
        self.key = nn.Linear(SPEC['dimension'], SPEC['dimension'], bias=True)
        with torch.no_grad():
            self.key.weight.copy_(final.attn.qkv.weight.chunk(3)[1])
            self.key.bias.copy_(final.attn.qkv.bias.chunk(3)[1])

    def forward(self, image):
        tokens = self.patch(image).flatten(2).transpose(1, 2)
        tokens = torch.cat((self.cls_token.expand(image.shape[0], -1, -1), tokens), dim=1)
        tokens = tokens + self.positions
        for block in self.blocks:
            tokens = block(tokens)
        return self.key(self.norm(tokens))[:, 1:, :]


def load_encoder(checkpoint=None, dino_repository=None):
    if checkpoint is None:
        checkpoint = dino_weights_directory() / 'dino_deitsmall8_pretrain.pth'
    checkpoint = Path(checkpoint)
    if not checkpoint.is_file():
        raise FileNotFoundError('Provide the local pretrained DINO checkpoint with --checkpoint')
    if dino_repository is None:
        from ..third_party.dino.vision_transformer import vit_small
        model = vit_small(patch_size=8, num_classes=0)
    else:
        repository = Path(dino_repository)
        if not repository.is_dir():
            raise FileNotFoundError('The explicitly supplied local DINO repository is missing')
        model = torch.hub.load(str(repository), 'dino_vits8', source='local', pretrained=False)
    model.load_state_dict(torch.load(checkpoint, map_location='cpu', weights_only=True), strict=True)
    return DinoKeyEncoder(model).eval(), encoder_id(checkpoint), checkpoint
