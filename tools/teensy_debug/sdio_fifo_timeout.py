"""Recover interrupted SDIO transfers at startup and guard FIFO waits."""

from pathlib import Path

Import("env")


def guard_fifo_waits(build_env, node):
    driver = Path(node.srcnode().get_abspath())
    if driver.parts[-4:] != ("SdFat", "src", "SdCard", "SdioTeensy.cpp"):
        return node

    # Teensyduino 1.62 checks only the first burst. A stalled later burst
    # would prevent the logger from returning an error to the flight loop.
    source = driver.read_text(encoding="utf-8")
    for flag, direction, busy in (
        ("BREN", "READ", "isBusyFifoRead"),
        ("BWEN", "WRITE", "isBusyFifoWrite"),
    ):
        original = f"    while (0 == (SDHC_PRSSTAT & SDHC_PRSSTAT_{flag})) {{\n    }}"
        if source.count(original) != 1:
            print(f"SDIO: unexpected SdFat FIFO wait ({flag}), using the installed driver")
            return node
        guarded = (
            f"    if ({busy}() && waitTimeout({busy})) {{\n"
            f"      return sdError(SD_CARD_ERROR_{direction}_FIFO);\n"
            "    }"
        )
        source = source.replace(original, guarded, 1)

    # Target the first CMD0 in SdioCard::begin, leaving the CMD8 retry intact.
    startup = "  initSDHC();\n  if (!cardCommand(CMD0_XFERTYP, 0)) {"
    if source.count(startup) != 1:
        raise RuntimeError("SDIO: cannot locate the initial CMD0 in SdioCard::begin")
    recovery = """  initSDHC();
  // A powered card may still be receiving a multi-block write after reset.
  if (cardCommand(CMD12_XFERTYP, 0) && yieldTimeout(isBusyDat)) {
    return sdError(SD_CARD_ERROR_STOP_TRAN);
  }
  // An unanswered CMD12 can leave CIHB set. Reset the host before CMD0.
"""
    source = source.replace(startup, recovery + startup, 1)

    # Patch a local build copy, keeping the shared framework intact.
    generated = Path(build_env.subst("$BUILD_DIR")) / "sdio_fifo_timeout" / driver.name
    generated.parent.mkdir(parents=True, exist_ok=True)
    data = source.encode("utf-8")
    if not generated.exists() or generated.read_bytes() != data:
        generated.write_bytes(data)
    return build_env.Object(str(generated), CPPPATH=[*build_env["CPPPATH"], str(driver.parent)])


if env["PIOENV"] in {"teensy41", "teensy41_debug"}:
    env.AddBuildMiddleware(guard_fifo_waits, "*SdioTeensy.cpp")
