"""独立进程捕获 GUI 图片，避免 Gazebo 同步 RPC 阻塞 Offboard 心跳。"""
import argparse
from pathlib import Path
import time
from gz.transport13 import Node
from gz.msgs10.stringmsg_pb2 import StringMsg
from gz.msgs10.boolean_pb2 import Boolean


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('directory', type=Path)
    args = parser.parse_args(); args.directory.mkdir(parents=True, exist_ok=True)
    node = Node()
    time.sleep(.2)
    result, response = node.request('/gui/screenshot', StringMsg(data=str(args.directory)), StringMsg, Boolean, 5000)
    print(result, response, flush=True)
    time.sleep(1)


if __name__ == '__main__':
    main()
