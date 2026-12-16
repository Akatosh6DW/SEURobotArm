#!/usr/bin/env python3
"""离线验收：python3 check_offline.py ./lab3_io（绝不连接硬件）。"""
import re
import subprocess
import sys
from pathlib import Path

# 直接依据接线表定义期望值，与程序内部状态计算无关。
COMMANDS = (('mount', '1', 0x01), ('unmount', '2', 0x02),
            ('vacuum', '3', 0x10), ('vent', '4', 0x20))
STATES = (('', 0), ('mount', 1), ('unmount', 2),
          ('vacuum', 0x10), ('vent', 0x20),
          ('mount\nvacuum', 0x11), ('mount\nvent', 0x21),
          ('unmount\nvacuum', 0x12), ('unmount\nvent', 0x22))
EVENT = re.compile(r'^(READY|SET|BREAK|STATUS|OFF) DO=0x([0-9A-Fa-f]{4}) '
                   r'DO0=(\d+) DO1=(\d+) DO4=(\d+) DO5=(\d+)\b')


def main():
    if len(sys.argv) != 2:
        print('用法: python3 check_offline.py ./lab3_io', file=sys.stderr)
        return 2
    binary = str(Path(sys.argv[1]).resolve())
    failures = []
    checks = 0

    def run(label, input_text, expected, code=0, mode=('--simulate',)):
        nonlocal checks
        checks += 1
        try:
            result = subprocess.run([binary, *mode], input=input_text, text=True,
                                    capture_output=True, timeout=5, encoding='utf-8',
                                    errors='replace')
        except (OSError, subprocess.TimeoutExpired) as exc:
            failures.append(f'{label}: 无法运行: {exc}')
            return
        events = []
        for line in result.stdout.splitlines():
            match = EVENT.match(line)
            if not match:
                continue
            event, mask, *bits = match.groups()
            mask = int(mask, 16)
            bits = tuple(map(int, bits))
            events.append((event, mask))
            if bits != tuple(int(bool(mask & bit)) for bit in (1, 2, 16, 32)):
                failures.append(f'{label}: 报告的位与 mask 不一致: {line}')
            if mask & 0x03 == 0x03 or mask & 0x30 == 0x30:
                failures.append(f'{label}: 输出互斥错误: {line}')
        if result.returncode != code:
            failures.append(f'{label}: 返回码 {result.returncode}，预期 {code}; stderr={result.stderr.strip()}')
        if events != expected:
            failures.append(f'{label}: 事件 {events}，预期 {expected}')
        if code == 2 and not result.stderr.strip():
            failures.append(f'{label}: 非法输入未报告错误')

    # 九种合法稳态中的每一种都尝试四个目标，检查换向前断电与另一组保持。
    for setup, initial in STATES:
        prefix = setup + '\n' if setup else ''
        setup_events = [('READY', 0)]
        mask = 0
        for word in setup.splitlines():
            value = next(item[2] for item in COMMANDS if item[0] == word)
            mask |= value
            setup_events.append(('SET', mask))
        for word, alias, target in COMMANDS:
            group = 0x03 if target in (1, 2) else 0x30
            retained = initial & ~group
            expected = list(setup_events)
            if initial & group and not initial & target:
                expected.append(('BREAK', retained))
            expected.extend([('SET', retained | target), ('STATUS', retained | target), ('OFF', 0)])
            run(f'{initial:02X} -> {word}', prefix + word + '\nstatus\nquit\n', expected)
            # 数字别名也从每一个稳态验证。
            run(f'{initial:02X} -> {alias}', prefix + alias + '\ns\nq\n', expected)

    run('默认仿真及 off', '1\n3\n0\ns\nq\n',
        [('READY', 0), ('SET', 1), ('SET', 17), ('OFF', 0), ('STATUS', 0), ('OFF', 0)], mode=())
    run('非法命令保持', '1\n3\ninvalid\ns\nquit\n',
        [('READY', 0), ('SET', 1), ('SET', 17), ('STATUS', 17), ('OFF', 0)], code=2)
    run('过长命令保持', '2\n4\n' + 'x' * 81 + '\ns\nq\n',
        [('READY', 0), ('SET', 2), ('SET', 34), ('STATUS', 34), ('OFF', 0)], code=2)
    run('EOF 清零', 'mount\nvacuum\n',
        [('READY', 0), ('SET', 1), ('SET', 17), ('OFF', 0)])
    run('EOF 前末行命令', 'unmount\nvent',
        [('READY', 0), ('SET', 2), ('SET', 34), ('OFF', 0)])
    run('空白及 help 保持', '  mount  \n\t\nh\ns\nq\n',
        [('READY', 0), ('SET', 1), ('STATUS', 1), ('OFF', 0)])

    # 逐位覆盖两种状态写法，且在已有输出上开启、关闭，检查其他位保持。
    for index in range(16):
        bit = 1 << index
        for on, off in (('on', 'off'), ('1', '0')):
            # 位 7 和位 8 横跨字节边界；被测位本身除外。
            initial = 0x0180 & ~bit
            setup = ''.join(f'do {i} on\n' for i in (7, 8) if i != index)
            setup_events = [('READY', 0)]
            mask = 0
            for i in (7, 8):
                if i != index:
                    mask |= 1 << i
                    setup_events.append(('SET', mask))
            expected = setup_events + [('SET', initial | bit), ('STATUS', initial | bit),
                                       ('SET', initial), ('STATUS', initial), ('OFF', 0)]
            run(f'DO{index} {on}/{off}', setup + f'do {index} {on}\ns\ndo {index} {off}\ns\nq\n', expected)

    # 通用命令和旧命令双向混用，换向时先断开冲突位，并保留其他组和高位。
    run('混用互锁',
        'do 15 on\ndo 8 on\nmount\ndo 4 on\ndo 1 on\nvent\n'
        'do 0 on\nvacuum\ns\nq\n',
        [('READY', 0), ('SET', 0x8000), ('SET', 0x8100), ('SET', 0x8101),
         ('SET', 0x8111), ('BREAK', 0x8110), ('SET', 0x8112),
         ('BREAK', 0x8102), ('SET', 0x8122), ('BREAK', 0x8120),
         ('SET', 0x8121), ('BREAK', 0x8101), ('SET', 0x8111),
         ('STATUS', 0x8111), ('OFF', 0)])
    run('高低字节清零', 'do 7 on\ndo 8 on\ndo 15 on\noff\ns\ndo 15 on\nq\n',
        [('READY', 0), ('SET', 0x80), ('SET', 0x180), ('SET', 0x8180),
         ('OFF', 0), ('STATUS', 0), ('SET', 0x8000), ('OFF', 0)])
    run('高位 EOF 清零', 'do 15 on\ndo 8 on\n',
        [('READY', 0), ('SET', 0x8000), ('SET', 0x8100), ('OFF', 0)])

    for command in ('do -1 on', 'do 16 on', 'do 999 on', 'do x on',
                    'do 1', 'do 1 on extra', 'do 1 toggle', 'do 1 2',
                    'do 1 on 0'):
        run(f'非法通用命令 {command}',
            f'do 15 on\nmount\n{command}\ns\nq\n',
            [('READY', 0), ('SET', 0x8000), ('SET', 0x8001),
             ('STATUS', 0x8001), ('OFF', 0)], code=2)

    if failures:
        print(f'失败：{checks} 项场景，发现 {len(failures)} 个问题')
        for failure in failures:
            print('  - ' + failure)
        return 1
    print(f'通过：{checks} 项离线场景；状态转换、互锁、非法输入和清零符合预期。')
    return 0


if __name__ == '__main__':
    sys.exit(main())
