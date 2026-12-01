# 实验一：配置 ROS 2 Humble（Ubuntu 22.04）


需要同学们已经在自己的电脑上成功虚拟化 **Ubuntu 22.04** ，然后执行下面的安装 ROS 2 Humble 的步骤


## 0. 检查系统

打开 Ubuntu 里的终端，执行：

```bash
. /etc/os-release                        # 载入系统版本变量
echo "VERSION_ID=${VERSION_ID}"          # 发行版号，应为 22.04
echo "CODENAME=${VERSION_CODENAME}"      # 代号，应为 jammy
echo "ARCH=$(dpkg --print-architecture)" # 架构，应为 amd64 或 arm64
locale                                   # 查看语言环境是否含 UTF-8
df -h /                                  # 查看根分区剩余空间
```

继续实验的条件：

- `VERSION_ID` 为 `22.04`，`CODENAME` 为 `jammy`
- `ARCH` 为 `amd64` 或 `arm64`
- `locale` 里能看到 `UTF-8`。若没有会在第 2 步时再生成
- 根分区剩余空间建议不少于 15 GB

## 1. 把 Ubuntu 软件源换成国内镜像

已经配置过Ubuntu软件源或可以访问外网的同学可跳过本步。

```bash
STAMP=$(date +%F-%H%M)  # 生成备份文件名用的时间戳
for f in /etc/apt/sources.list /etc/apt/sources.list.d/ubuntu.sources; do
  if [ -f "$f" ]; then
    sudo cp -a "$f" "${f}.bak.${STAMP}"  # 备份原软件源
    # 把 archive、security、ports 三个官方域名换成清华镜像
    sudo sed -i -E \
      -e 's@//[^/]*archive\.ubuntu\.com@//mirrors.tuna.tsinghua.edu.cn@g' \
      -e 's@//security\.ubuntu\.com@//mirrors.tuna.tsinghua.edu.cn@g' \
      -e 's@//ports\.ubuntu\.com@//mirrors.tuna.tsinghua.edu.cn@g' \
      "$f"
  fi
done
```

查看当前源：

```bash
# 列出软件源条目，确认域名已换成国内镜像
grep -nE 'deb |URIs:' /etc/apt/sources.list /etc/apt/sources.list.d/ubuntu.sources 2>/dev/null
```

结果里应能看到 `jammy` 和国内镜像域名，且不再出现上面三个 Ubuntu 官方域名。

更新索引。这一步应只访问国内镜像域名：

```bash
sudo apt update  # 刷新软件包索引
```

成功时最后一行是 `Reading package lists... Done`。

## 2. 安装基础工具（可选：补上 UTF-8）

```bash
sudo apt install -y software-properties-common          # 安装软件源管理工具
sudo add-apt-repository -y universe                     # 启用 universe 仓库
sudo apt install -y curl ca-certificates gnupg locales  # 安装下载、证书、密钥和语言工具
```

`add-apt-repository` 结束后若索引又访问 `archive.ubuntu.com`，把第 1 步的替换再执行一次，然后 `sudo apt update`。

若运行 `locale` 命令的结果中里已有 `UTF-8` 就跳过下面三行。没有则执行：

```bash
sudo locale-gen en_US en_US.UTF-8                       # 生成 en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8  # 设为系统默认语言
export LANG=en_US.UTF-8                                 # 当前终端立即生效
```

## 3. 添加 ROS 2 软件源

若以前添加过 ROS 源，先清掉旧配置。没有则跳过：

```bash
# 若装过 ros2-apt-source，先卸载，避免和后面手写的源冲突
if dpkg -s ros2-apt-source >/dev/null 2>&1; then
  sudo apt remove -y ros2-apt-source
fi
sudo rm -f /etc/apt/sources.list.d/ros2.list /etc/apt/sources.list.d/ros2.sources  # 删除旧的 ROS 源文件
```

下载并安装目前的 ROS 签名公钥。任一步失败时，后面的命令不会继续：

```bash
# 从清华镜像下载 ROS 公钥；下载失败则不会执行后面的校验
sudo curl -fsSL -o /usr/share/keyrings/ros-archive-keyring.gpg https://mirrors.tuna.tsinghua.edu.cn/rosdistro/ros.key \
&& gpg --show-keys /usr/share/keyrings/ros-archive-keyring.gpg  
# 打印公钥，确认文件有效
```

写入 jammy 的 ROS 2 软件源。

```bash
# 写入 Ubuntu 22.04（jammy）的 ROS 2 软件源，并用上面的公钥校验
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] https://mirrors.tuna.tsinghua.edu.cn/ros2/ubuntu jammy main" | sudo tee /etc/apt/sources.list.d/ros2.list
sudo apt update  # 刷新索引，使新源生效
```

## 4. 升级系统后安装 Humble

```bash
sudo apt upgrade -y  # 先升级已安装的软件包
```

```bash
sudo apt install -y ros-humble-desktop ros-dev-tools  # 安装 Humble 桌面版和开发工具
```

## 5. 写入环境变量
```bash
grep -qxF 'source /opt/ros/humble/setup.bash' ~/.bashrc || echo 'source /opt/ros/humble/setup.bash' >> ~/.bashrc
source /opt/ros/humble/setup.bash  # 当前终端立即加载 ROS 环境
echo "$ROS_DISTRO"                 # 输出应为 humble
```


## 6. 初始化 rosdep


```bash
sudo mkdir -p /etc/ros/rosdep/sources.list.d  # 创建 rosdep 源列表目录
# 把下面到 EOF 为止的国内源写入 rosdep 配置
sudo tee /etc/ros/rosdep/sources.list.d/20-default.list >/dev/null <<'EOF'
yaml https://mirrors.tuna.tsinghua.edu.cn/rosdistro/rosdep/osx-homebrew.yaml osx
yaml https://mirrors.tuna.tsinghua.edu.cn/rosdistro/rosdep/base.yaml
yaml https://mirrors.tuna.tsinghua.edu.cn/rosdistro/rosdep/python.yaml
yaml https://mirrors.tuna.tsinghua.edu.cn/rosdistro/rosdep/ruby.yaml
EOF

# 追加环境变量，让以后的终端也走国内索引
grep -qxF 'export ROSDISTRO_INDEX_URL=https://mirrors.tuna.tsinghua.edu.cn/rosdistro/index-v4.yaml' ~/.bashrc || echo 'export ROSDISTRO_INDEX_URL=https://mirrors.tuna.tsinghua.edu.cn/rosdistro/index-v4.yaml' >> ~/.bashrc
export ROSDISTRO_INDEX_URL=https://mirrors.tuna.tsinghua.edu.cn/rosdistro/index-v4.yaml  # 当前终端立即生效

# 用当前用户执行，不要加 sudo
rosdep update --rosdistro humble  # 按 Humble 更新 rosdep 缓存
# 结束时应出现 `updated cache in /home/<用户名>/.ros/rosdep/sources.cache`
```



## 7. 验收

关掉旧终端，新开两个终端。验收看文字输出。

终端 A：

```bash
echo "$ROS_DISTRO"              # 确认发行版为 humble
ros2 run demo_nodes_cpp talker  # 持续发布 Hello World
```

终端 B：

```bash
ros2 run demo_nodes_py listener  # 订阅并打印收到的消息
```

终端 A 持续打印 `Publishing: 'Hello World: ...' `，终端 B 打印 `I heard: [Hello World: ...]`。两边都用 `Ctrl+C` 结束。

再确认开发工具在新终端里可用：

```bash
command -v colcon  # 应打印 colcon 的路径
command -v rosdep  # 应打印 rosdep 的路径
```
