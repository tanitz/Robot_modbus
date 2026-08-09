import sys
import threading

import rclpy
from rclpy.executors import MultiThreadedExecutor
from PyQt5.QtWidgets import QApplication

from .moveit_client import MoveItClient
from .plc_client import PlcClient
from .main_window import MainWindow


def main():
    rclpy.init()
    moveit_client = MoveItClient()
    plc_client = PlcClient()

    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(moveit_client)
    executor.add_node(plc_client)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    app = QApplication(sys.argv)
    win = MainWindow(moveit_client, plc_client)
    win.show()
    exit_code = app.exec_()

    plc_client.disconnect_plc()
    executor.shutdown()
    rclpy.shutdown()
    spin_thread.join(timeout=2.0)
    sys.exit(exit_code)


if __name__ == '__main__':
    main()
