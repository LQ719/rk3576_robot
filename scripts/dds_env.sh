#!/usr/bin/env bash
# source 本文件，让当前终端及其子进程使用相同 DDS 域。
# 已指定的域和 RMW 优先，联调两端需要采用相容的发现配置。
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-20}"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
# 取消仅本机通信的限制，允许通过网络发现板端节点。
unset ROS_LOCALHOST_ONLY
