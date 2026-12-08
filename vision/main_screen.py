#!/usr/bin/env python3
"""本地HDMI数字测试，不连接机器人串口。Esc退出。"""
import os
import tkinter as tk
os.environ.setdefault("DISPLAY", ":0")
def main():
    root=tk.Tk()
    root.title("Nano HDMI Number Test")
    root.configure(bg="#101820")
    root.attributes("-fullscreen",True)
    root.bind("<Escape>",lambda event:root.destroy())
    tk.Label(root,text="123456",font=("DejaVu Sans",100,"bold"),fg="white",bg="#101820").pack(expand=True)
    root.mainloop()
if __name__=="__main__":main()
