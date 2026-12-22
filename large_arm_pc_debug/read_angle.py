"""大臂J0～J6 USB-CAN只读角度入口；--query允许读取参数和请求反馈。"""
from hardware.motor_reader import main

if __name__ == "__main__":
    raise SystemExit(main())
