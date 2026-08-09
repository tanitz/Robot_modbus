# gui package — split of plc_gui_v1_3.py:
#   PLC.py          — Modbus connection, PlcServo client, PLC register table
#   Jog_controll.py — joint jog + Cartesian (tool tip) jog
#   points.py       — global teach-point registry + Points tab
#   variables.py    — program variables D0-D15 (+ PLC D1000+ mirror) + Vars tab
#   program_ui.py   — program teach/run page (steps, sequencer, CALL stack)
#   gui_main.py     — main window layout / page assembly + ROS node + main()
#   gui_main_v1.py  — touch layout for the 10.1" panel (re-parents the above)
