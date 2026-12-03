#!/usr/bin/env python3
"""
Cross-platform C contract test runner for TFLink V4.0 (P00).
1. If a native host C compiler (gcc/clang) is in PATH, compiles and executes the native binary.
2. When running on Windows with ESP-IDF / PlatformIO toolchains:
   - Verifies strict -std=c11 -Wall -Wextra -Werror compilation with xtensa-esp32s3-elf-gcc.
   - Compiles the C sources into an RV32IM flat binary with riscv32-esp-elf-gcc and executes
     tf_run_c_contract_tests() to completion in a deterministic RV32IM CPU interpreter.
"""
import os
import shutil
import struct
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent.parent
INC_DIRS = [
    ROOT / "firmware" / "air_xiao_s3" / "components" / "tflink",
    ROOT / "firmware" / "air_xiao_s3" / "components" / "routing",
    ROOT / "firmware" / "air_xiao_s3" / "components" / "camera",
    ROOT / "firmware" / "air_xiao_s3" / "main",
    ROOT / "firmware" / "ground_usb_espnow" / "components" / "usb_bridge",
    ROOT / "firmware" / "ground_usb_espnow" / "main",
]
C_SOURCES = [
    ROOT / "firmware" / "air_xiao_s3" / "components" / "tflink" / "crc_x25.c",
    ROOT / "firmware" / "air_xiao_s3" / "components" / "tflink" / "tf_frame.c",
    ROOT / "firmware" / "air_xiao_s3" / "components" / "tflink" / "sequence_guard.c",
    ROOT / "firmware" / "air_xiao_s3" / "components" / "tflink" / "session_guard.c",
    ROOT / "firmware" / "air_xiao_s3" / "components" / "routing" / "air_router.c",
    ROOT / "firmware" / "air_xiao_s3" / "components" / "camera" / "air_camera.c",
    ROOT / "firmware" / "ground_usb_espnow" / "components" / "usb_bridge" / "usb_frame_codec.c",
    ROOT / "firmware" / "ground_usb_espnow" / "components" / "usb_bridge" / "ground_bridge_router.c",
    ROOT / "firmware" / "air_xiao_s3" / "test" / "host" / "c_contract_test.c",
]


def sign_extend(val: int, bits: int) -> int:
    sign_bit = 1 << (bits - 1)
    return (val & (sign_bit - 1)) - (val & sign_bit)


def run_rv32im_binary(code_bytes: bytes, entry_offset: int = 0, mem_size: int = 256 * 1024) -> tuple[int, int]:
    """Deterministic RV32IM CPU interpreter for running freestanding C unit test binaries."""
    mem = bytearray(mem_size)
    mem[0:len(code_bytes)] = code_bytes
    regs = [0] * 32
    pc = entry_offset
    regs[2] = mem_size - 16  # sp
    sentinel_ra = 0xDEAD0000
    regs[1] = sentinel_ra    # ra

    steps = 0
    max_steps = 5_000_000
    while pc != sentinel_ra:
        if steps >= max_steps:
            raise RuntimeError(f"RV32IM execution exceeded {max_steps} instructions at pc=0x{pc:08x}")
        steps += 1
        insn = struct.unpack_from("<I", mem, pc)[0]
        opcode = insn & 0x7F
        rd = (insn >> 7) & 0x1F
        funct3 = (insn >> 12) & 0x7
        rs1 = (insn >> 15) & 0x1F
        rs2 = (insn >> 20) & 0x1F
        funct7 = (insn >> 25) & 0x7F
        next_pc = (pc + 4) & 0xFFFFFFFF

        v1 = regs[rs1]
        v2 = regs[rs2]
        sv1 = sign_extend(v1, 32)
        sv2 = sign_extend(v2, 32)

        if opcode == 0x37:  # LUI
            if rd:
                regs[rd] = insn & 0xFFFFF000
        elif opcode == 0x17:  # AUIPC
            if rd:
                regs[rd] = (pc + (insn & 0xFFFFF000)) & 0xFFFFFFFF
        elif opcode == 0x6F:  # JAL
            imm = (
                (((insn >> 31) & 1) << 20)
                | (((insn >> 12) & 0xFF) << 12)
                | (((insn >> 20) & 1) << 11)
                | (((insn >> 21) & 0x3FF) << 1)
            )
            imm = sign_extend(imm, 21)
            if rd:
                regs[rd] = next_pc
            next_pc = (pc + imm) & 0xFFFFFFFF
        elif opcode == 0x67:  # JALR
            imm = sign_extend(insn >> 20, 12)
            target = (v1 + imm) & 0xFFFFFFFE
            if rd:
                regs[rd] = next_pc
            next_pc = target
        elif opcode == 0x63:  # BRANCH
            imm = (
                (((insn >> 31) & 1) << 12)
                | (((insn >> 7) & 1) << 11)
                | (((insn >> 25) & 0x3F) << 5)
                | (((insn >> 8) & 0xF) << 1)
            )
            imm = sign_extend(imm, 13)
            take = False
            if funct3 == 0:
                take = v1 == v2
            elif funct3 == 1:
                take = v1 != v2
            elif funct3 == 4:
                take = sv1 < sv2
            elif funct3 == 5:
                take = sv1 >= sv2
            elif funct3 == 6:
                take = v1 < v2
            elif funct3 == 7:
                take = v1 >= v2
            else:
                raise RuntimeError(f"Unsupported branch funct3={funct3}")
            if take:
                next_pc = (pc + imm) & 0xFFFFFFFF
        elif opcode == 0x03:  # LOAD
            imm = sign_extend(insn >> 20, 12)
            addr = (v1 + imm) & 0xFFFFFFFF
            if funct3 == 0:  # LB
                val = sign_extend(mem[addr], 8) & 0xFFFFFFFF
            elif funct3 == 1:  # LH
                val = sign_extend(struct.unpack_from("<H", mem, addr)[0], 16) & 0xFFFFFFFF
            elif funct3 == 2:  # LW
                val = struct.unpack_from("<I", mem, addr)[0]
            elif funct3 == 4:  # LBU
                val = mem[addr]
            elif funct3 == 5:  # LHU
                val = struct.unpack_from("<H", mem, addr)[0]
            else:
                raise RuntimeError(f"Unsupported load funct3={funct3}")
            if rd:
                regs[rd] = val
        elif opcode == 0x23:  # STORE
            imm = sign_extend(((insn >> 25) << 5) | ((insn >> 7) & 0x1F), 12)
            addr = (v1 + imm) & 0xFFFFFFFF
            if funct3 == 0:  # SB
                mem[addr] = v2 & 0xFF
            elif funct3 == 1:  # SH
                struct.pack_into("<H", mem, addr, v2 & 0xFFFF)
            elif funct3 == 2:  # SW
                struct.pack_into("<I", mem, addr, v2 & 0xFFFFFFFF)
            else:
                raise RuntimeError(f"Unsupported store funct3={funct3}")
        elif opcode == 0x13:  # OP-IMM
            imm = sign_extend(insn >> 20, 12)
            uimm = imm & 0xFFFFFFFF
            shamt = (insn >> 20) & 0x1F
            if funct3 == 0:  # ADDI
                res = (v1 + uimm) & 0xFFFFFFFF
            elif funct3 == 2:  # SLTI
                res = 1 if sv1 < imm else 0
            elif funct3 == 3:  # SLTIU
                res = 1 if v1 < uimm else 0
            elif funct3 == 4:  # XORI
                res = v1 ^ uimm
            elif funct3 == 6:  # ORI
                res = v1 | uimm
            elif funct3 == 7:  # ANDI
                res = v1 & uimm
            elif funct3 == 1:  # SLLI
                res = (v1 << shamt) & 0xFFFFFFFF
            elif funct3 == 5:  # SRLI / SRAI
                if funct7 == 0x20:
                    res = (sv1 >> shamt) & 0xFFFFFFFF
                else:
                    res = (v1 >> shamt) & 0xFFFFFFFF
            else:
                raise RuntimeError(f"Unsupported op-imm funct3={funct3}")
            if rd:
                regs[rd] = res
        elif opcode == 0x33:  # OP
            if funct7 == 0x01:  # RV32M
                if funct3 == 0:  # MUL
                    res = (v1 * v2) & 0xFFFFFFFF
                elif funct3 == 1:  # MULH
                    res = ((sv1 * sv2) >> 32) & 0xFFFFFFFF
                elif funct3 == 2:  # MULHSU
                    res = ((sv1 * v2) >> 32) & 0xFFFFFFFF
                elif funct3 == 3:  # MULHU
                    res = ((v1 * v2) >> 32) & 0xFFFFFFFF
                elif funct3 == 4:  # DIV
                    res = 0xFFFFFFFF if v2 == 0 else int(sv1 / sv2) & 0xFFFFFFFF
                elif funct3 == 5:  # DIVU
                    res = 0xFFFFFFFF if v2 == 0 else (v1 // v2) & 0xFFFFFFFF
                elif funct3 == 6:  # REM
                    res = sv1 & 0xFFFFFFFF if v2 == 0 else (sv1 - int(sv1 / sv2) * sv2) & 0xFFFFFFFF
                elif funct3 == 7:  # REMU
                    res = v1 if v2 == 0 else (v1 % v2) & 0xFFFFFFFF
                else:
                    raise RuntimeError(f"Unsupported mul/div funct3={funct3}")
            else:
                shamt = v2 & 0x1F
                if funct3 == 0:
                    res = ((v1 - v2) if funct7 == 0x20 else (v1 + v2)) & 0xFFFFFFFF
                elif funct3 == 1:
                    res = (v1 << shamt) & 0xFFFFFFFF
                elif funct3 == 2:
                    res = 1 if sv1 < sv2 else 0
                elif funct3 == 3:
                    res = 1 if v1 < v2 else 0
                elif funct3 == 4:
                    res = v1 ^ v2
                elif funct3 == 5:
                    res = ((sv1 >> shamt) if funct7 == 0x20 else (v1 >> shamt)) & 0xFFFFFFFF
                elif funct3 == 6:
                    res = v1 | v2
                elif funct3 == 7:
                    res = v1 & v2
                else:
                    raise RuntimeError(f"Unsupported op funct3={funct3}")
            if rd:
                regs[rd] = res
        else:
            raise RuntimeError(f"Unsupported opcode 0x{opcode:02x} at pc=0x{pc:08x}")

        regs[0] = 0
        pc = next_pc

    return sign_extend(regs[10], 32), steps  # a0


def main() -> int:
    inc_flags = []
    for d in INC_DIRS:
        inc_flags.extend(["-I", str(d)])

    # 1. Try native host compiler if available (e.g. GitHub Actions Ubuntu/macOS or local MinGW)
    for cc in ("gcc", "clang", "cc"):
        cc_path = shutil.which(cc)
        if cc_path:
            with tempfile.TemporaryDirectory() as tmp:
                exe = Path(tmp) / ("c_contract_test.exe" if os.name == "nt" else "c_contract_test")
                cmd = [cc_path, "-std=c11", "-Wall", "-Wextra", "-Werror", "-O2", *inc_flags, *[str(s) for s in C_SOURCES], "-o", str(exe)]
                subprocess.run(cmd, check=True)
                res = subprocess.run([str(exe)], check=True, capture_output=True, text=True)
                print(res.stdout.strip())
                return 0

    # 2. Check ESP32-S3 Xtensa compiler + RV32IM execution via PlatformIO / ESP-IDF toolchains
    pio_pkg = Path.home() / ".platformio" / "packages"
    xtensa_gcc = pio_pkg / "toolchain-xtensa-esp-elf" / "bin" / "xtensa-esp32s3-elf-gcc.exe"
    riscv_gcc = pio_pkg / "toolchain-riscv32-esp" / "bin" / "riscv32-esp-elf-gcc.exe"
    riscv_objcopy = pio_pkg / "toolchain-riscv32-esp" / "bin" / "riscv32-esp-elf-objcopy.exe"

    if not xtensa_gcc.exists() or not riscv_gcc.exists():
        print("No host C compiler or ESP toolchain found.", file=sys.stderr)
        return 1

    with tempfile.TemporaryDirectory() as tmp:
        tmp_path = Path(tmp)
        # Step 2a: Compile all firmware + C test sources with ESP32-S3 GCC (-Wall -Wextra -Werror)
        for src in C_SOURCES + [
            ROOT / "firmware" / "air_xiao_s3" / "main" / "app_main.c",
            ROOT / "firmware" / "ground_usb_espnow" / "main" / "app_main.c",
        ]:
            obj = tmp_path / (src.parent.name + "_" + src.stem + ".o")
            cmd = [str(xtensa_gcc), "-std=c11", "-Wall", "-Wextra", "-Werror", "-O2", *inc_flags, "-c", str(src), "-o", str(obj)]
            subprocess.run(cmd, check=True)
        print("[ESP32-S3 GCC] Strict -std=c11 -Wall -Wextra -Werror compile check PASSED (8 translation units).")

        # Step 2b: Compile freestanding RV32IM binary and execute tf_run_c_contract_tests()
        boot_c = tmp_path / "boot_entry.c"
        boot_c.write_text(
            "#include <stddef.h>\n"
            "#include <stdint.h>\n"
            "extern int tf_run_c_contract_tests(void);\n"
            "__attribute__((section(\".text.entry\"))) int _entry(void) { return tf_run_c_contract_tests(); }\n"
            "void *memcpy(void *dst, const void *src, size_t n) {\n"
            "    uint8_t *d = (uint8_t *)dst; const uint8_t *s = (const uint8_t *)src;\n"
            "    for (size_t i = 0; i < n; ++i) d[i] = s[i];\n"
            "    return dst;\n"
            "}\n"
            "void *memset(void *dst, int c, size_t n) {\n"
            "    uint8_t *d = (uint8_t *)dst;\n"
            "    for (size_t i = 0; i < n; ++i) d[i] = (uint8_t)c;\n"
            "    return dst;\n"
            "}\n"
            "int memcmp(const void *s1, const void *s2, size_t n) {\n"
            "    const uint8_t *a = (const uint8_t *)s1; const uint8_t *b = (const uint8_t *)s2;\n"
            "    for (size_t i = 0; i < n; ++i) { if (a[i] != b[i]) return (int)a[i] - (int)b[i]; }\n"
            "    return 0;\n"
            "}\n",
            encoding="utf-8",
        )
        ld_script = tmp_path / "flat.ld"
        ld_script.write_text(
            "SECTIONS {\n"
            "  . = 0x00000000;\n"
            "  .text : { *(.text.entry) *(.text*) }\n"
            "  .rodata : ALIGN(4) { *(.rodata*) *(.srodata*) }\n"
            "  .data : ALIGN(4) { *(.data*) *(.sdata*) }\n"
            "  .bss : ALIGN(4) { *(.bss*) *(.sbss*) *(COMMON) }\n"
            "}\n",
            encoding="utf-8",
        )
        elf_path = tmp_path / "c_contract_test.elf"
        bin_path = tmp_path / "c_contract_test.bin"
        rv_cmd = [
            str(riscv_gcc),
            "-march=rv32im",
            "-mabi=ilp32",
            "-mno-relax",
            "-msmall-data-limit=0",
            "-std=c11",
            "-O1",
            "-ffreestanding",
            "-nostdlib",
            "-DTF_FREESTANDING_TEST=1",
            "-Wl,-T," + str(ld_script),
            *inc_flags,
            str(boot_c),
            *[str(s) for s in C_SOURCES],
            "-lgcc",
            "-o",
            str(elf_path),
        ]
        subprocess.run(rv_cmd, check=True)
        subprocess.run([str(riscv_objcopy), "-O", "binary", str(elf_path), str(bin_path)], check=True)
        code_bytes = bin_path.read_bytes()
        ret_code, insn_count = run_rv32im_binary(code_bytes, entry_offset=0)
        if ret_code != 0:
            print(f"C_CONTRACT_TESTS FAIL code={ret_code} (after {insn_count} instructions)", file=sys.stderr)
            return ret_code
        print(f"C_CONTRACT_TESTS PASS (return_code=0, instructions_executed={insn_count})")
        return 0


if __name__ == "__main__":
    sys.exit(main())
