# NUR FÜR native_test UNTER WINDOWS: Bus::Tcp (src/TPUart/Emulator/Bus/Tcp.cpp) spricht Winsock, und MinGW/gcc
# braucht dafür ws2_32 beim Linken. "#pragma comment(lib, ...)" kennt nur MSVC, und ein festes -lws2_32 in
# platformio.ini scheiterte unter Linux und macOS - deshalb dieser Schalter, der es nur unter Windows anhängt.
Import("env")

import sys

if sys.platform == "win32":
    env.Append(LIBS=["ws2_32"])
