"""Hook only the pinned Teensy core's flight UARTs and first USB CDC endpoint.

Generate build-local copies. Refuse an incompatible core instead of silently
shipping a receiver that sleeps forever with no interrupt producer.
"""
from pathlib import Path

Import("env")


def adapt_rx(build_env, node):
    path = Path(node.srcnode().get_abspath())
    if path.parent.name != "teensy4" or path.name not in ("HardwareSerial.cpp", "usb_serial.c", "usb.c"):
        return node
    code = path.read_text(encoding="utf-8")

    def insert(marker, extra):
        nonlocal code
        if code.count(marker) != 1:
            raise RuntimeError(f"Unsupported Teensy RX driver {path.name}: {marker}")
        code = code.replace(marker, marker + "\n" + extra)

    if path.name == "HardwareSerial.cpp":
        # The core still owns TX and non-DMA ports. Reading DATA here would steal
        # bytes from eDMA, including on an interrupt raised solely by TX.
        code = 'extern "C" void coflyUartDmaIrq(void *);\n' + code
        marker = "if (port->STAT & (LPUART_STAT_RDRF | LPUART_STAT_IDLE)) {"
        if code.count(marker) != 1:
            raise RuntimeError("Unsupported Teensy UART IRQ handler")
        code = code.replace(marker, """if (port->BAUD & LPUART_BAUD_RDMAE) {
            coflyUartDmaIrq(this);
        } else """ + marker)
    elif path.name == "usb_serial.c":
        code = "extern void coflyUsbPacket(const unsigned char *, unsigned);\n" + code
        insert("// received a packet with data", """        coflyUsbPacket(rx_buffer + i * CDC_RX_SIZE_480, len);
        rx_queue_transfer(i);
        return;""")
    else:
        code = "extern void coflyUsbSession(int);\n" + code
        insert("usb_cdc_line_rtsdtr = setup.wValue;", "            coflyUsbSession(setup.wValue & 1);")
        insert("usb_serial_reset();", "        coflyUsbSession(0);")

    target = Path(build_env.subst("$BUILD_DIR")) / "frame_rx" / path.name
    target.parent.mkdir(parents=True, exist_ok=True)
    data = code.encode("utf-8")
    if not target.exists() or target.read_bytes() != data:
        target.write_bytes(data)
    return build_env.Object(str(target), CPPPATH=[*build_env["CPPPATH"], str(path.parent)])


if env["PIOENV"] in {"teensy41", "teensy41_debug"}:
    for driver in ("HardwareSerial.cpp", "usb_serial.c", "usb.c"):
        env.AddBuildMiddleware(adapt_rx, "*" + driver)
