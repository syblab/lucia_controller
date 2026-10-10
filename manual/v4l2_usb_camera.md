
## Setup

```bash
sudo apt install v4l2loopback-utils
```

## How to use

デバイスの情報を表示
```bash
v4l2-ctl -d /dev/video0 --all
```

対応解像度の表示
```bash
v4l2-ctl -d /dev/video0 --list-formats-ext
```

解像度の表示
```bash
v4l2-ctl -d /dev/video0 --set-fmt-video=width=2560,height=1440 --set-parm=30
```

```bash
v4l2-ctl -d /dev/video0 --list-ctrls-menu
```