"""Use SdFat's existing timeout for every FIFO burst on the built-in card."""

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

    # Patch a local build copy, keeping the shared framework intact.
    generated = Path(build_env.subst("$BUILD_DIR")) / "sdio_fifo_timeout" / driver.name
    generated.parent.mkdir(parents=True, exist_ok=True)
    data = source.encode("utf-8")
    if not generated.exists() or generated.read_bytes() != data:
        generated.write_bytes(data)
    return build_env.Object(str(generated), CPPPATH=[*build_env["CPPPATH"], str(driver.parent)])


if env["PIOENV"] in {"teensy41", "teensy41_debug"}:
    env.AddBuildMiddleware(guard_fifo_waits, "*SdioTeensy.cpp")
