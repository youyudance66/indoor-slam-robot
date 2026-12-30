"""Windows companion to RViz; opens only when a lost goal can be retried."""
from pathlib import Path
import sys
import time

from retry_mailbox import read_offer, request_retry


def main(directory):
    import tkinter as tk
    from tkinter import ttk

    root = tk.Tk()
    root.withdraw()
    root.title('ROS 小车 · 导航中断')
    root.resizable(False, False)
    root.attributes('-topmost', True)
    label = ttk.Label(root, justify='left')
    label.pack(padx=18, pady=(16, 8))
    displayed, dismissed, sent = None, None, 0.

    def dismiss():
        nonlocal dismissed
        dismissed = displayed
        root.withdraw()

    def confirm():
        nonlocal sent
        try:
            if request_retry(directory, displayed):
                sent = time.monotonic()
                button.state(['disabled'])
        except OSError:
            label.config(text='未能提交，请再点一次。')

    def refresh():
        nonlocal displayed, sent
        if (directory/'finish').exists():
            root.destroy()
            return
        offer = read_offer(directory)
        # 新提议使用新的标识；关闭旧提示不会把后续提示一并隐藏。
        if offer != displayed:
            displayed, sent = offer, 0.
            if offer is None or offer == dismissed:
                root.withdraw()
            else:
                label.config(text=f"目标 {offer['goal']} 因反馈中断已停车。\n数据已恢复，可从当前位置重新规划。")
                root.deiconify()
        button.state(['disabled'] if sent and time.monotonic()-sent < 1. else ['!disabled'])
        root.after(100, refresh)

    button = ttk.Button(root, text='继续原目标', command=confirm)
    button.pack(padx=18, pady=(0, 16))
    root.protocol('WM_DELETE_WINDOW', dismiss)
    refresh()
    root.mainloop()


if __name__ == '__main__':
    main(Path(sys.argv[1]))
