# Attribution and licenses

The repository retains the upstream [GPLv3 license](../LICENCE). Bundled
components keep their original notices; model weights and datasets are not
automatically relicensed under the source-code license.

| Component | Role and attribution |
|---|---|
| [VINS-Mono](https://github.com/HKUST-Aerial-Robotics/VINS-Mono) | Base estimator, feature tracking and camera models. Authors: Tong Qin, Peiliang Li, Zhenfei Yang and Shaojie Shen, HKUST Aerial Robotics Group. GPLv3. |
| [camodocal](https://github.com/hengli/camodocal) | Camera calibration/model code inherited through VINS-Mono; retain embedded notices. |
| [DINO](https://github.com/facebookresearch/dino) | ViT definitions and pretrained representation. Bundled definitions retain their [Apache-2.0 license](../loose_vpr_retrieval/src/vpr_loose_retrieval/third_party/dino/LICENSE). |
| [SuperPoint](https://github.com/magicleap/SuperPointPretrainedNetwork), [LightGlue](https://github.com/cvg/LightGlue) | Local feature extraction and matching. Check the particular upstream model/export terms for redistributed weights. |
| Local feature TensorRT wrappers | Inherited local `dpl` sources and NVIDIA buffer helpers; see [bundled source notes](../loose_vpr_matcher/third_party/README.md), original file notices and [VINS-Fusion license](../loose_vpr_matcher/third_party/VINS-Fusion-LICENCE). |
| [GeographicLib](https://geographiclib.sourceforge.io/) | Geographic coordinate conversion; bundled subset retains its [license](../loose_vpr_fusion/third_party/GeographicLib/LICENSE.txt). |
| Ceres, Eigen, OpenCV, GDAL, Boost, ROS, CUDA, TensorRT, PyTorch | External build/runtime dependencies; distributed under their respective project terms. |

The original project-page diagrams in `support_files/images/` contain no
satellite imagery. Dataset bags, map tiles, DSMs, generated descriptors and
paper PDFs are not bundled. Add imagery or publication files only with the
appropriate redistribution permission and source attribution.

Upstream estimator reference:

> Tong Qin, Peiliang Li and Shaojie Shen. VINS-Mono: A Robust and Versatile
> Monocular Visual-Inertial State Estimator. IEEE Transactions on Robotics,
> 34(4):1004–1020, 2018. DOI: 10.1109/TRO.2018.2853729.
