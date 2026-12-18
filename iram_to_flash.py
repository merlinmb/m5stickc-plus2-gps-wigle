"""Link libc's date/time and buffered stdio code into flash instead of IRAM.

Arduino core 3.3.13 keeps it in IRAM, which overflows by about 9.5 KB once
Wi-Fi and the Bluetooth controller are both linked in. None of it runs from
interrupts or while the flash cache is off. The linker script is patched in
the build directory; the shared framework package is not modified.
"""
from pathlib import Path

Import("env")

OBJECTS = (
    "strftime strptime mktime tzset_r tzcalc_limits lcltime_r gmtime_r "
    "fvwrite findfp fflush refill makebuf fclose"
).split()

libs = env.PioPlatform().get_package_dir("framework-arduinoespressif32-libs")
text = (Path(libs) / "esp32" / "ld" / "sections.ld").read_text(encoding="utf-8")

for name in OBJECTS:
    token = f"*libc.a:libc_a-{name}.*"
    iram_rule = f" {token}(.literal .literal.* .text .text.*)\n"
    flash_start = text.index("  .flash.text :")
    # The flash rule repeats its exclusion list for .literal, .literal.*, .text and .text.*
    if text.count(iram_rule) != 1 or text.count(token + " ", flash_start) != 4:
        raise SystemExit(f"iram_to_flash.py: unexpected sections.ld layout for {name}")
    # Stop excluding the object from the general flash rule, then drop its IRAM rule.
    text = text[:flash_start] + text[flash_start:].replace(token + " ", "")
    text = text.replace(iram_rule, "")

build_dir = Path(env.subst("$BUILD_DIR"))
build_dir.mkdir(parents=True, exist_ok=True)
(build_dir / "sections.ld").write_text(text, encoding="utf-8")
# Searched before the package's own linker script directory.
env.Prepend(LIBPATH=[str(build_dir)])
