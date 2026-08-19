# 频谱灯项目

## 1. 开发环境

> [快速入门 - ESP32-C3 - — ESP-IDF 编程指南 v6.0.2 文档](https://docs.espressif.com/projects/esp-idf/zh_CN/v6.0.2/esp32c3/get-started/index.html)

- Ubuntu 24.04 LTS
- ESP-IDF: V6.0.2

## 2. 使用步骤

```Bash
# 加载开发环境
source "/home/<username>/.espressif/tools/activate_idf_v6.0.2.sh"

# 设置编译目标
idf.py set-target esp32c3

# 设置编译配置
idf.py menuconfig

# 引入组件
idf.py reconfigure

# 编译
idf.py build

# 清理缓存
idf.py fullclean
```

## 3. 烧录

首先，请安装最新的 Python。然后安装 esptool，使用如下命令：

```Bash
pip install esptool
```

从 Linux 云服务器下载 `merged-flash.bin` 或者其它原始二进制文件，使用如下命令进行烧录：

```Bash
# 使用合并二进制文件烧录
python -m esptool --chip esp32c3 -b 460800 `
    --before default-reset `
    --after hard-reset write-flash `
    --flash-mode dio `
    --flash-size 2MB `
    --flash-freq 80m `
    0x0 merged-flash.bin

# 使用原始二进制文件烧录
python -m esptool --chip esp32c3 -b 460800 `
    --before default-reset `
    --after hard-reset write-flash `
    --flash-mode dio `
    --flash-size 2MB `
    --flash-freq 80m `
    0x0 bootloader.bin `
    0x8000 partition-table.bin `
    0x10000 audio-visualizer.bin
```