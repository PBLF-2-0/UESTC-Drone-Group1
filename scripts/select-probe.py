#!/usr/bin/env python3
"""Select a connected ST-LINK by serial; never silently choose among two targets."""
import os
import re
import sys
from pathlib import Path
serials=[]
for device in Path('/sys/bus/usb/devices').iterdir():
    try:
        if (device/'idVendor').read_text().strip()!='0483':
            continue
        if (device/'idProduct').read_text().strip() not in ('3748','374b','374e','374f'):
            continue
        serial=(device/'serial').read_text().strip()
        if re.fullmatch(r'[A-Za-z0-9_-]+',serial):
            serials.append(serial)
    except OSError:
        pass
serials.sort()
if len(set(serials))!=len(serials):
    sys.exit('检测到序列号重复的调试器，请只连接目标板对应的一个。')
requested=(sys.argv[1] if len(sys.argv)>1 else '') or os.environ.get('STLINK_SERIAL','')
if requested:
    if requested not in serials:
        sys.exit('指定的ST-LINK未连接：'+requested)
    print(requested)
elif len(serials)==1:
    print(serials[0])
elif not serials:
    sys.exit('没有检测到ST-LINK，请检查USB数据线和调试器连接。')
else:
    print('检测到多个ST-LINK，请选择目标：',file=sys.stderr)
    for index,serial in enumerate(serials,1):
        print(f'  {index}. {serial}',file=sys.stderr)
    if not sys.stdin.isatty():
        sys.exit('请在终端选择，或设置STLINK_SERIAL指定序列号。')
    print('输入编号：',end='',flush=True,file=sys.stderr)
    answer=sys.stdin.readline().strip()
    if not answer.isdecimal() or not 1<=int(answer)<=len(serials):
        sys.exit('无效选择，未操作开发板。')
    print(serials[int(answer)-1])
