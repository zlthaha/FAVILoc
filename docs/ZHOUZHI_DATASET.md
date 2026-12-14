# Zhouzhi UAV Dataset v1.0

## Use and attribution

Zhouzhi UAV Dataset v1.0 is provided for noncommercial use only. Its release
rights are held by Chang'an University, the InBDS Research Group, Letian Zhang,
XIN LI, and other contributing rights holders. Please credit the dataset and
its contributors and state the dataset version and sequences used.

See `LICENSE.md` in the dataset download for the scope and status of the
license notice. That notice lists CC BY-NC 4.0 as a proposed license for the
project-owned data; it does not itself grant redistribution or adaptation
rights. The repository's [GPLv3 license](../LICENCE) applies to the code, not
to the dataset. Third-party satellite imagery in `DOM/` is subject to its
provider's terms and is excluded from the dataset license notice.

## Verify the download

Use either the ROS 1 or ROS 2 recordings, as appropriate for your installation.
After downloading the required files, keep the original directory layout and
run this command from the dataset root next to the supplied `SHA256SUMS`:

```bash
sha256sum --ignore-missing -c SHA256SUMS
```

This verifies the manifest entries for files present locally. It does not
check that all files needed for your chosen workflow were downloaded.

## 中文说明

周至无人机数据集 v1.0 仅限非商业使用。发布权归长安大学、InBDS 课题组、
Letian Zhang、XIN LI 及其他相关权利人。引用时请注明数据集版本及所用序列。
许可范围和状态以数据包内的 `LICENSE.md` 为准；其中 CC BY-NC 4.0 仍为拟议许可，
该说明本身不授予再分发或改编权。代码的 GPLv3 许可不适用于数据集；
`DOM/` 中的第三方影像遵循其提供方条款。

下载后保留原目录结构，在数据集根目录按上方命令校验已下载文件。
