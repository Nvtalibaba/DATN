"""Independent verification suite for STM32H723ZGT6 Silicon Max Performance (550 MHz)
& Vectorized PC Kinematics (`AGENTS.md` Section 5) with 100% Zero Pinout Change invariant.
"""

from __future__ import annotations

import os
from pathlib import Path
import re
import shutil
import struct
import subprocess
import sys
import tempfile
import time

import numpy as np
import pytest

_TESTS_DIR = Path(__file__).resolve().parent
_PYTHON_DIR = _TESTS_DIR.parent
_STM_ROOT = _PYTHON_DIR.parent
_ENCODER_DIR = _STM_ROOT / "stm" / "ENCODER"
_LD_PATH = _ENCODER_DIR / "STM32H723ZGTX_FLASH.ld"
_MAIN_C_PATH = _ENCODER_DIR / "Core" / "Src" / "main.c"
_MAP_PATH = _ENCODER_DIR / "Debug" / "ENCODER.map"
_ELF_PATH = _ENCODER_DIR / "Debug" / "ENCODER.elf"

if str(_PYTHON_DIR) not in sys.path:
    sys.path.insert(0, str(_PYTHON_DIR))


def test_zero_pinout_change_invariant():
    """Lock 100% STM32H723 I/O pinout: STEP, DIR, ENA, ALM, PB14 BRAKE, PC0 ESTOP, TIM1/2/3/4/23/24, USART1 PA9/PA10."""
    src = _MAIN_C_PATH.read_text(encoding="utf-8", errors="ignore")

    def _norm(s: str) -> str:
        return re.sub(r"\s+", "", s)

    expected_lines = {
        "step_pin": "staticconstio_pinstep_pin[AXES]={{GPIOE,9},{GPIOB,4},{GPIOD,12},{GPIOA,0},{GPIOC,6},{GPIOE,5}};",
        "dir_pin": "staticconstio_pindir_pin[AXES]={{GPIOD,0},{GPIOD,1},{GPIOD,3},{GPIOD,4},{GPIOD,5},{GPIOD,6}};",
        "step_port_idx": "staticconstuint8_tstep_port_idx[AXES]={4u,1u,3u,0u,2u,4u};",
        "step_bsrr_xor": "staticconstuint32_tstep_bsrr_xor[AXES]={(1u<<9)|(1u<<25),(1u<<4)|(1u<<20),(1u<<12)|(1u<<28),(1u<<0)|(1u<<16),(1u<<6)|(1u<<22),(1u<<5)|(1u<<21)};",
        "dir_pin_bit": "staticconstuint32_tdir_pin_bit[AXES]={1u<<0,1u<<1,1u<<3,1u<<4,1u<<5,1u<<6};",
        "ena_pin": "staticconstio_pinena_pin[AXES]={{GPIOE,2},{GPIOE,6},{GPIOE,7},{GPIOE,8},{GPIOE,10},{GPIOE,12}};",
        "alm_pin": "staticconstio_pinalm_pin[AXES]={{GPIOF,2},{GPIOF,3},{GPIOF,4},{GPIOF,5},{GPIOE,13},{GPIOE,14}};",
        "brake_pin": "staticconstio_pinbrake_pin={GPIOB,14};",
        "estop_pin": "staticconstio_pinestop_pin={GPIOC,0};",
        "enc_cfg": (
            "staticconstenc_cfgenc[AXES]={"
            "{TIM1,{GPIOA,8},{GPIOE,11},1,1,16},"
            "{TIM2,{GPIOA,15},{GPIOB,3},1,1,32},"
            "{TIM3,{GPIOA,6},{GPIOA,7},2,2,16},"
            "{TIM4,{GPIOB,6},{GPIOB,7},2,2,16},"
            "{TIM23,{GPIOF,0},{GPIOF,1},13,13,32},"
            "{TIM24,{GPIOF,11},{GPIOF,12},14,14,32}"
            "};"
        ),
    }

    norm_src = _norm(src)
    for key, exact in expected_lines.items():
        assert exact in norm_src, f"PINOUT INVARIANT BROKEN for {key}: expected {exact}"

    assert "pin_mode((io_pin){GPIOA,9},2,7,0);" in norm_src, "USART1 TX PA9 AF7 changed!"
    assert "pin_mode((io_pin){GPIOA,10},2,7,1);" in norm_src, "USART1 RX PA10 AF7 changed!"
    assert "SYSCFG_EXTICR1_EXTI0_PC" in src, "EXTI0 PC0 mapping changed!"


def test_linker_itcm_0x0400_and_dtcm_stack():
    """Verify .itcm_text at 0x00000400 (non-NULL 63K) and _estack + heap/stack in DTCMRAM (0x20020000)."""
    text = _LD_PATH.read_text(encoding="utf-8", errors="ignore")
    assert re.search(r"_estack\s*=\s*ORIGIN\(DTCMRAM\)\s*\+\s*LENGTH\(DTCMRAM\)\s*;", text)
    assert re.search(r"ITCMRAM\s*\(xrw\)\s*:\s*ORIGIN\s*=\s*0x00000400,\s*LENGTH\s*=\s*63K", text)
    assert re.search(r"DTCMRAM\s*\(xrw\)\s*:\s*ORIGIN\s*=\s*0x20000000,\s*LENGTH\s*=\s*128K", text)
    assert "_siitcm = LOADADDR(.itcm_text);" in text
    assert re.search(r"\.itcm_text\s*:.*?_sitcm\s*=\s*\.;.*?\*\(\.itcm_text\*?\).*?_eitcm\s*=\s*\.;.*?>\s*ITCMRAM\s+AT>\s*FLASH", text, flags=re.S)
    assert re.search(r"\._user_heap_stack\s*(?:\(NOLOAD\)\s*)?:.*?>\s*DTCMRAM", text, flags=re.S)


def test_protocol_queue_cap_64_and_2mbps_baud_and_status_5bit_clamp():
    """Verify protocol QUEUE_CAP=64, SUPPORTED_BAUDS includes 2000000, and 5-bit status clamp preserves driver_mask."""
    from modules import protocol

    assert protocol.QUEUE_CAP == 64
    assert tuple(protocol.SUPPORTED_BAUDS) == (460800, 921600, 2000000)

    raw_baud = protocol.pack_set_baud(2000000, seq=17)
    dec = protocol.Decoder()
    frames = dec.feed(raw_baud, final=True)
    assert len(frames) == 1
    kind, seq, payload = frames[0]
    assert kind == protocol.ROBOT_SET_BAUD == 0x27
    assert seq == 17
    assert struct.unpack("<I", payload)[0] == 2000000

    # Verify 5-bit saturated count (31) + 6-bit driver_mask (0x3F) in packed status (no corruption across bits)
    rq_val = 31 | (0x07 << 5) | (0x38 << 8)
    status_pl = struct.pack("<IBB6i6iHB", 1234, 0x01, 0x00, *(0,) * 12, rq_val, 10)
    st = protocol.parse_status(status_pl)
    assert st["queued"] == 31
    assert st["driver_mask"] == 0x3F
    assert st["firmware_version"] == 10

    diag_pl = struct.pack("<10I16s16I", *(0,) * 10, b"\x00" * 16, 1, 1, 0x31524650, 500, 10, 1200, 2500, 4400, 550000000, 1000, 0x32524650, 1, 10, 20, 5, 5)
    diag = protocol.parse_rx_diagnostics(diag_pl)
    assert diag["fill_max_cycles"] == 4400
    assert diag["system_core_clock_hz"] == 550000000


def test_encoder_map_and_main_c_550mhz_silicon_features():
    """Verify ENCODER.map placement & main.c ITCM/DTCM VTOR/DCache/HW-CRC/CORDIC/DMA2 TX/QUEUE_CAP=64/2Mbps."""
    map_text = _MAP_PATH.read_text(encoding="utf-8", errors="ignore")
    src = _MAIN_C_PATH.read_text(encoding="utf-8", errors="ignore")

    # ENCODER.map checks: ITCMRAM 0x00000400, DTCMRAM stack 0x20020000, .dtcm section & ITCM symbols
    assert re.search(r"0x20020000\s+_estack\s*=", map_text)
    m_itcm = re.search(r"\.itcm_text\s+0x([0-9a-fA-F]+)\s+0x([0-9a-fA-F]+)", map_text)
    assert m_itcm is not None, ".itcm_text section missing in ENCODER.map"
    itcm_addr = int(m_itcm.group(1), 16)
    itcm_size = int(m_itcm.group(2), 16)
    assert itcm_addr == 0x00000400
    assert itcm_size > 0
    assert re.search(r"0x00000400\s+_sitcm\s*=", map_text)
    m_eitcm = re.search(r"0x([0-9a-fA-F]+)\s+_eitcm\s*=", map_text)
    assert m_eitcm is not None and int(m_eitcm.group(1), 16) >= itcm_addr + itcm_size

    eitcm_addr = int(m_eitcm.group(1), 16)
    for sym in (
        "robot_crc16_hw",
        "DMA2_Stream1_IRQHandler",
        "USART1_IRQHandler",
        "EXTI0_IRQHandler",
        "TIM6_DAC_IRQHandler",
        "DMA1_Stream4_IRQHandler",
    ):
        m_sym = re.search(rf"0x([0-9a-fA-F]+)\s+{sym}\b", map_text)
        assert m_sym is not None, f"{sym} missing from ENCODER.map"
        sym_addr = int(m_sym.group(1), 16)
        assert itcm_addr <= sym_addr < eitcm_addr, f"{sym} at 0x{sym_addr:08x} outside ITCM [0x{itcm_addr:08x}, 0x{eitcm_addr:08x})"

    m_dtcm = re.search(r"\.dtcm\s+0x([0-9a-fA-F]+)\s+0x([0-9a-fA-F]+)", map_text)
    assert m_dtcm is not None, ".dtcm section missing in ENCODER.map"
    dtcm_addr = int(m_dtcm.group(1), 16)
    assert 0x20000000 <= dtcm_addr < 0x20020000
    assert int(m_dtcm.group(2), 16) >= 192 * 4

    # main.c ITCM copy, DTCM VTOR, ICache/DCache
    assert '#define ROBOT_ITCM_FUNC __attribute__((section(".itcm_text"), optimize("O3")))' in src
    assert "static uint32_t dtcm_vector_table[256] __attribute__((section(\".dtcm\"), aligned(1024)));" in src
    m_init = re.search(r"static\s+void\s+Motion_Init_ITCM_VTOR_And_Cache\s*\(\s*void\s*\)\s*\{.*?\n\}", src, flags=re.S)
    assert m_init is not None
    init_body = m_init.group(0)
    assert "SCB_InvalidateICache();" in init_body
    assert "SCB->VTOR = (uint32_t)dtcm_vector_table;" in init_body
    assert "SCB_EnableDCache();" in init_body
    assert re.search(r"int\s+main\s*\(\s*void\s*\).*?Motion_Init_ITCM_VTOR_And_Cache\(\s*\)\s*;", src, flags=re.S)

    # Critical ITCM functions
    for fn_sig in (
        "ROBOT_ITCM_FUNC void robot_feed(",
        "ROBOT_ITCM_FUNC static inline int pvt_hermite_peak_ok(",
        "ROBOT_ITCM_FUNC static inline void pvt_compute_cubic_q46(",
        "ROBOT_ITCM_FUNC uint16_t robot_crc16_hw(",
        "ROBOT_ITCM_FUNC static void usart1_tx_kick_dma(",
        "ROBOT_ITCM_FUNC void DMA2_Stream0_IRQHandler(",
        "ROBOT_ITCM_FUNC void DMA2_Stream1_IRQHandler(",
        "ROBOT_ITCM_FUNC void USART1_IRQHandler(",
        "ROBOT_ITCM_FUNC void EXTI0_IRQHandler(",
        "ROBOT_ITCM_FUNC void TIM6_DAC_IRQHandler(",
        "ROBOT_ITCM_FUNC static void sample_encoders(",
        "ROBOT_ITCM_NOLOOP static void dma_fill_half_pvt(",
        "ROBOT_ITCM_FUNC static void dma_fill_half(",
        "ROBOT_ITCM_FUNC void DMA1_Stream4_IRQHandler(",
    ):
        assert fn_sig in src, f"Missing ITCM placement: {fn_sig}"

    # DTCM local_wave + active_mask + DWT->CYCCNT in dma_fill_half_pvt
    m_fill = re.search(r"ROBOT_ITCM_NOLOOP\s+static\s+void\s+dma_fill_half_pvt\s*\(.*?\n\}", src, flags=re.S)
    assert m_fill is not None
    assert '#define ROBOT_ITCM_NOLOOP __attribute__((section(".itcm_text"),' in src
    fill_body = m_fill.group(0)
    assert "uint32_t local_wave[STEP_DMA_PORTS][PVT_DMA_HALF];" in fill_body
    assert "uint8_t active_mask = 0u;" in fill_body
    assert "DWT->CYCCNT" in fill_body and "fill_max_cycles" in fill_body

    # Hardware CRC-16/CCITT-FALSE with 32-bit __REV word feed & tail byte feed
    m_crc = re.search(r"ROBOT_ITCM_FUNC\s+uint16_t\s+robot_crc16_hw\s*\([^)]*\)\s*\{.*?\n\}", src, flags=re.S)
    assert m_crc is not None
    crc_body = m_crc.group(0)
    assert "RCC_AHB4ENR_CRCEN" in crc_body
    assert "CRC->POL = 0x1021u;" in crc_body
    assert "CRC->INIT = 0xFFFFu;" in crc_body
    assert "*(__IO uint32_t *)(&CRC->DR) = __REV(w);" in crc_body
    assert "*(__IO uint8_t *)(&CRC->DR) = data[i];" in crc_body

    # Hardware CORDIC selftest
    m_cordic = re.search(r"static\s+uint8_t\s+cordic_hw_selftest\s*\(\s*void\s*\)\s*\{.*?\n\}", src, flags=re.S)
    assert m_cordic is not None
    assert "RCC_AHB2ENR_CORDICEN" in m_cordic.group(0)
    assert "CORDIC->CSR" in m_cordic.group(0)
    assert "cordic_selftest_ok = cordic_hw_selftest();" in src

    # DMA2_Stream1 USART1_TX + DMAMUX1_Channel9
    assert "DMAMUX1_Channel9->CCR = DMA_REQUEST_USART1_TX;" in src
    assert "DMA2_Stream1->PAR = (uint32_t)&USART1->TDR;" in src
    assert "DMA2_Stream1->M0AR = (uint32_t)uart_tx_dma_buf;" in src

    # QUEUE_CAP 64u, 5-bit payload[54] clamp preserving 6-bit driver_mask, and 2000000 baud in ROBOT_SET_BAUD (0x27)
    assert "#define QUEUE_CAP 64u" in src
    assert "uint8_t count_5b = (cur_count > 31u) ? 31u : cur_count;" in src
    assert "payload[54]=(uint8_t)((count_5b & 0x1Fu) | ((cur_driver_mask & 0x07u) << 5u));" in src
    assert "(cur_driver_mask & 0x38u)" in src
    assert "ROBOT_SET_BAUD=0x27u" in src
    assert "new_baud != 460800u && new_baud != 921600u && new_baud != 2000000u" in src


def test_main_c_550mhz_arm_none_eabi_gcc_compile_zero_warnings():
    """Compile STM32 main.c with arm-none-eabi-gcc (-O2 -Wall -Wextra) producing 0 errors and 0 warnings."""
    bat_text = (_ENCODER_DIR / "build_stm32.bat").read_text(encoding="utf-8", errors="ignore")
    m_gcc = re.search(r'set\s+"GCC_DIR=([^"]+)"', bat_text)
    gcc_exe = Path(m_gcc.group(1)) / "arm-none-eabi-gcc.exe" if m_gcc else None
    if gcc_exe is None or not gcc_exe.is_file():
        found = shutil.which("arm-none-eabi-gcc.exe") or shutil.which("arm-none-eabi-gcc")
        assert found, "arm-none-eabi-gcc not found"
        gcc_exe = Path(found)

    with tempfile.TemporaryDirectory() as td:
        out_obj = Path(td) / "main.o"
        cmd = [
            str(gcc_exe),
            str(_MAIN_C_PATH),
            "-mcpu=cortex-m7",
            "-std=gnu11",
            "-g3",
            "-DDEBUG",
            "-DUSE_PWR_LDO_SUPPLY",
            "-DUSE_HAL_DRIVER",
            "-DSTM32H723xx",
            "-c",
            f"-I{_ENCODER_DIR / 'Core' / 'Inc'}",
            f"-I{_ENCODER_DIR / 'Drivers' / 'STM32H7xx_HAL_Driver' / 'Inc'}",
            f"-I{_ENCODER_DIR / 'Drivers' / 'STM32H7xx_HAL_Driver' / 'Inc' / 'Legacy'}",
            f"-I{_ENCODER_DIR / 'Drivers' / 'CMSIS' / 'Device' / 'ST' / 'STM32H7xx' / 'Include'}",
            f"-I{_ENCODER_DIR / 'Drivers' / 'CMSIS' / 'Include'}",
            "-O2",
            "-Wall",
            "-Wextra",
            "-ffunction-sections",
            "-fdata-sections",
            "--specs=nano.specs",
            "-mfpu=fpv5-d16",
            "-mfloat-abi=hard",
            "-mthumb",
            "-o",
            str(out_obj),
        ]
        res = subprocess.run(cmd, capture_output=True, text=True, timeout=60)
        assert res.returncode == 0, f"arm-none-eabi-gcc failed (rc={res.returncode}):\n{res.stderr}"
        assert res.stderr.strip() == "", f"Expected 0 warnings, got:\n{res.stderr}"
        assert out_obj.is_file() and out_obj.stat().st_size > 0


def test_pc_vectorization_fk_batch_speed_accuracy_views_plot_data_and_importtime():
    """Verify fk_batch/fk_tcp_batch <1e-12 mm vs fk_all over 1000 configs, speedup, views/plot_data usage, and importtimes."""
    from modules import dh_thuan, thong_so_robot as ts

    rng = np.random.default_rng(20261206)
    Q = rng.uniform(ts.Q_MIN_RAD, ts.Q_MAX_RAD, size=(1000, 6))

    # Warm up lazy numpy constants inside dh_thuan
    _ = dh_thuan.fk_batch(Q[:4])

    t0 = time.perf_counter()
    P_batch = dh_thuan.fk_batch(Q)
    t_batch_ms = (time.perf_counter() - t0) * 1000.0

    t1 = time.perf_counter()
    P_tcp_batch = dh_thuan.fk_tcp_batch(Q)
    t_tcp_ms = (time.perf_counter() - t1) * 1000.0

    t2 = time.perf_counter()
    P_loop = np.asarray([dh_thuan.fk_all(q)[6, :3, 3] for q in Q], dtype=np.float64)
    t_loop_ms = (time.perf_counter() - t2) * 1000.0

    err_batch_mm = float(np.max(np.abs(P_batch - P_loop)))
    err_tcp_mm = float(np.max(np.abs(P_tcp_batch - P_loop)))
    assert err_batch_mm < 1e-12, f"fk_batch max error {err_batch_mm:.3e} mm >= 1e-12 mm (<1e-15 m)"
    assert err_tcp_mm < 1e-12, f"fk_tcp_batch max error {err_tcp_mm:.3e} mm >= 1e-12 mm (<1e-15 m)"
    assert t_batch_ms < 15.0, f"fk_batch 1000 configs took {t_batch_ms:.2f} ms >= 15 ms"
    assert t_tcp_ms < 15.0, f"fk_tcp_batch 1000 configs took {t_tcp_ms:.2f} ms >= 15 ms"
    assert t_batch_ms < t_loop_ms * 0.25, f"fk_batch ({t_batch_ms:.2f} ms) not >=4x faster than loop ({t_loop_ms:.2f} ms)"

    # V2: bad shape (N, 7) raises ValueError, pre-allocated out (M=64 > N=16) returns exact slice (16, 3)/(16, 4, 4)
    Q7 = np.zeros((16, 7), dtype=np.float64)
    with pytest.raises(ValueError):
        dh_thuan.fk_batch(Q7)
    with pytest.raises(ValueError):
        dh_thuan.fk_tcp_batch(Q7)
    out_3 = np.full((64, 3), np.nan, dtype=np.float64)
    out_44 = np.full((64, 4, 4), np.nan, dtype=np.float64)
    res_p16 = dh_thuan.fk_tcp_batch(Q[:16], out=out_3)
    res_t16 = dh_thuan.fk_batch(Q[:16], return_full=True, out=out_44)
    assert res_p16.shape == (16, 3) and np.allclose(res_p16, P_loop[:16], atol=1e-12)
    assert res_t16.shape == (16, 4, 4) and np.allclose(res_t16[:, :3, 3], P_loop[:16], atol=1e-12)

    # V2: first-time plot_data.fk_tcp_batch(return_full=True) & views.fk_batch without TypeError
    from modules import plot_data, views
    T_pd = plot_data.fk_tcp_batch(Q[:8], return_full=True)
    P_vw = views.fk_batch(Q[:8])
    assert T_pd.shape == (8, 4, 4) and P_vw.shape == (8, 3)

    # V2: plot_data.planned_kinematics(6001 pts @ 5 ms) < 25 ms & quantities("Gia tốc XYZ")[:, 3] >= 0
    q_6k = np.tile(ts.Q_HOME_DO, (6001, 1))
    q_6k[:, 1] += np.linspace(-5.0, 5.0, 6001)
    t_6k = np.arange(6001, dtype=np.float64) * 0.005
    pts_6k = np.column_stack((t_6k, q_6k))
    _ = plot_data.planned_kinematics(pts_6k)
    tk0 = time.perf_counter()
    pk_res = plot_data.planned_kinematics(pts_6k)
    tk_ms = (time.perf_counter() - tk0) * 1000.0
    assert tk_ms < 25.0, f"planned_kinematics 6001 pts took {tk_ms:.2f} ms >= 25 ms"
    assert len(pk_res["t"]) == 6001

    qty_acc = plot_data.quantities(t_6k[:200], q_6k[:200], mode="Gia tốc XYZ", include_path=True)
    assert qty_acc.shape == (200, 4)
    assert float(np.min(qty_acc[:, 3])) >= 0.0
    assert np.allclose(qty_acc[:, 3], np.linalg.norm(qty_acc[:, :3], axis=1), atol=1e-12)

    # Verify views.py & plot_data.py actually route batch kinematics through dh_thuan vectorized helpers
    views_src = (_PYTHON_DIR / "modules" / "views.py").read_text(encoding="utf-8", errors="ignore")
    plot_src = (_PYTHON_DIR / "modules" / "plot_data.py").read_text(encoding="utf-8", errors="ignore")
    assert "fk_batch(" in views_src and "fk_all_joints_batch(" in views_src
    assert "fk_batch(" in plot_src and "fk_tcp_batch(" in plot_src and "fk_all_joints_batch(" in plot_src

    # Verify cold-parse importtime budgets (min of 3 runs)
    env = dict(os.environ, PYTHONDONTWRITEBYTECODE="1")
    for mod, limit_ms in (
        ("modules.protocol", 5.0),
        ("modules.dh_thuan", 50.0),
        ("modules.trajectory", 150.0),
        ("realtime", 650.0),
    ):
        samples = []
        for _ in range(3):
            proc = subprocess.run(
                [sys.executable, "-B", "-X", "importtime", "-c", f"import {mod}"],
                cwd=str(_PYTHON_DIR),
                env=env,
                capture_output=True,
                text=True,
                timeout=15,
                check=True,
            )
            m = re.search(rf"import time:\s+\d+\s+\|\s+(\d+)\s+\|\s+{re.escape(mod)}\b", proc.stderr)
            assert m is not None, f"Missing importtime line for {mod}"
            samples.append(int(m.group(1)) / 1000.0)
        assert min(samples) < limit_ms, f"{mod} importtime {min(samples):.2f} ms >= {limit_ms} ms ({samples})"


def _mirror_pvt_hermite_peak_ok(dp: int, v0_q: int, v1_q: int, dt_slots: int, max_peak_hz: float = 201000.0) -> int:
    """Exact mirror of main.c pvt_hermite_peak_ok."""
    if dp == 0 and (v0_q != 0 or v1_q != 0):
        return 0
    if dp > 0 and (v0_q < 0 or v1_q < 0):
        return 0
    if dp < 0 and (v0_q > 0 or v1_q > 0):
        return 0
    dt_s = float(dt_slots if dt_slots > 0 else 1) / 400000.0
    v0 = float(v0_q) / 0.16
    v1 = float(v1_q) / 0.16
    v_avg = float(dp) / dt_s
    c1 = v0
    c2 = 3.0 * v_avg - 2.0 * v0 - v1
    c3 = v0 + v1 - 2.0 * v_avg
    if abs(v0) > max_peak_hz or abs(v1) > max_peak_hz or abs(v_avg) > max_peak_hz:
        return 0
    if abs(c3) > 1e-9:
        u_star = -c2 / (3.0 * c3)
        if 0.0 < u_star < 1.0:
            v_ext = c1 - (c2 * c2) / (3.0 * c3)
            if abs(v_ext) > max_peak_hz:
                return 0
            if (dp > 0 and v_ext < -1e-6) or (dp < 0 and v_ext > 1e-6):
                return 0
    return 1


def _sim_main_c_pvt_slot_engine_fast(segs, start_pulses):
    """Bit-exact mirror of main.c dma_fill_half_pvt slot state machine (Q17.46)."""
    q46_one = 1 << 46
    q46_half = 1 << 45
    q46_quarter = q46_one // 4
    q46_third = q46_one // 3
    inv_rate = 1.0 / (0.16 * 400000.0)
    q_scale = float(q46_one)

    cur_pulses = np.asarray(start_pulses, dtype=np.int64).tolist()
    pending = [0] * 6
    hold = [0] * 6
    cool = [0] * 6
    dguard = [0] * 6
    cur_dir = [0] * 6

    intra_times = []
    intra_pulses = []
    global_slot = 0

    for dt_slots, dp_t, v0_t, v1_t in segs:
        dt_i = int(dt_slots)
        inv_t = 1.0 / float(dt_i if dt_i > 0 else 1)
        inv_t2 = inv_t * inv_t
        inv_t3 = inv_t2 * inv_t
        vel_q46 = [0] * 6
        acc_q46 = [0] * 6
        jrk_q46 = [0] * 6
        emitted = [0] * 6
        pos_q46 = [0] * 6
        for ax in range(6):
            v0s = float(v0_t[ax]) * inv_rate
            v1s = float(v1_t[ax]) * inv_rate
            d_dp = float(dp_t[ax])
            a = (v0s + v1s) * inv_t2 - 2.0 * d_dp * inv_t3
            b = 3.0 * d_dp * inv_t2 - (2.0 * v0s + v1s) * inv_t
            c = v0s
            v_val = (a + b + c) * q_scale
            a_val = (6.0 * a + 2.0 * b) * q_scale
            j_val = (6.0 * a) * q_scale
            vel_q46[ax] = int(v_val + 0.5) if v_val >= 0.0 else int(v_val - 0.5)
            acc_q46[ax] = int(a_val + 0.5) if a_val >= 0.0 else int(a_val - 0.5)
            jrk_q46[ax] = int(j_val + 0.5) if j_val >= 0.0 else int(j_val - 0.5)

        for k in range(dt_i):
            is_last = k == dt_i - 1
            for ax in range(6):
                held = False
                cooling = False
                dg_slot = False
                if hold[ax] > 0:
                    hold[ax] -= 1
                    held = True
                elif cool[ax] > 0:
                    cool[ax] -= 1
                    cooling = True
                if dguard[ax] > 0:
                    dguard[ax] -= 1
                    dg_slot = True

                p_ax = pos_q46[ax] + vel_q46[ax]
                v_ax = vel_q46[ax] + acc_q46[ax]
                acc_q46[ax] += jrk_q46[ax]
                vel_q46[ax] = v_ax
                while p_ax >= q46_half:
                    p_ax -= q46_one
                    pending[ax] += 1
                    emitted[ax] += 1
                while p_ax <= -q46_half:
                    p_ax += q46_one
                    pending[ax] -= 1
                    emitted[ax] -= 1
                if is_last:
                    diff = int(dp_t[ax]) - emitted[ax]
                    if diff != 0:
                        pending[ax] += diff
                        emitted[ax] += diff
                    p_ax = 0
                pos_q46[ax] = p_ax

                if not held and not cooling and hold[ax] == 0 and cool[ax] == 0 and pending[ax] != 0:
                    want_dir = 1 if pending[ax] > 0 else -1
                    if cur_dir[ax] != want_dir:
                        cur_dir[ax] = want_dir
                        dguard[ax] = 2
                    elif not dg_slot and dguard[ax] == 0:
                        abs_p = pending[ax] if pending[ax] >= 0 else -pending[ax]
                        abs_v = v_ax if v_ax >= 0 else -v_ax
                        if abs_v <= q46_quarter and abs_p <= 1:
                            hold[ax] = 1
                            cool[ax] = 2
                        elif abs_v <= q46_third and abs_p <= 1:
                            hold[ax] = 1
                            cool[ax] = 1
                        else:
                            hold[ax] = 0
                            cool[ax] = 1
                        pending[ax] -= want_dir
                        cur_pulses[ax] += want_dir

            global_slot += 1
            if 0 < k < dt_i - 1 and (k % 400) == 0:
                intra_times.append(global_slot / 400000.0)
                intra_pulses.append(cur_pulses[:])

    return {
        "end_pulses": np.asarray(cur_pulses, dtype=np.int64),
        "pending_pulses": pending,
        "intra_times": np.asarray(intra_times, dtype=np.float64),
        "intra_pulses": np.asarray(intra_pulses, dtype=np.int64),
    }


def test_pvt_q1746_5ms_200hz_bit_exact_simulation_and_peak_ok():
    """Verify 5 ms (200 Hz, dt_slots=2000) excel_cycle + to_pvt_segments + main.c slot simulation: RMS < 5 um, 0 drift, 100% peak_ok."""
    from scipy.interpolate import CubicSpline
    from modules import dh_thuan, thong_so_robot as ts, trajectory

    spd_4000 = np.asarray(ts.steps_per_degree_for_ppr(4000.0), dtype=np.float64)
    rates_4k = [r * 4000.0 for r in ts.SAFE_MOTOR_RPS_45V]
    acc_4k = [a * 4000.0 for a in ts.SAFE_MOTOR_ACCEL_RPS2_45V]

    raw_xz = {
        "worksheet": "Sagittal5ms",
        "xyz_columns": ("X", "Y", "Z"),
        "removed_duplicate_rows": [],
        "input_P": np.array(
            [
                [360.0, 0.0, 290.0],
                [400.0, 0.0, 290.0],
                [430.0, 0.0, 310.0],
                [390.0, 0.0, 330.0],
            ],
            dtype=np.float64,
        ),
        "input_RPY": np.tile([180.0, 0.0, 0.0], (4, 1)),
        "input_rows": np.array([2, 3, 4, 5], dtype=np.int64),
    }

    pts = np.asarray(
        trajectory.excel_cycle(
            "",
            spacing_mm=2.0,
            dt_s=0.005,
            steps_per_degree=spd_4000,
            max_rate=rates_4k,
            max_accel=acc_4k,
            allow_above_hardware=True,
            raw_data=raw_xz,
            enable_toppra=True,
            enable_zvd=True,
            brush_lag_mm=2.5,
            pulses_per_rev=4000.0,
        ),
        dtype=np.float64,
    )
    segs = trajectory.to_pvt_segments(pts, spd_4000, max_rate=rates_4k)
    assert len(segs) == len(pts) - 1 > 100
    assert all(s[0] == 2000 for s in segs), "All 5 ms (200 Hz) segments must have dt_slots == 2000"

    dp_sum = np.sum([np.asarray(s[1], dtype=np.int64) for s in segs], axis=0)
    assert np.array_equal(dp_sum, np.zeros(6, dtype=np.int64)), f"Non-zero net pulse drift: {dp_sum}"

    for dt_sl, dp_t, v0_t, v1_t in segs:
        for ax in range(6):
            assert _mirror_pvt_hermite_peak_ok(int(dp_t[ax]), int(v0_t[ax]), int(v1_t[ax]), int(dt_sl)) == 1

    start_p = np.rint(pts[0, 1:7] * spd_4000).astype(np.int64)
    sim = _sim_main_c_pvt_slot_engine_fast(segs, start_p)
    assert np.array_equal(sim["end_pulses"], start_p), "0 pulse drift invariant violated at end of closed loop"
    assert sim["pending_pulses"] == [0] * 6

    q_quant = np.rint(pts[:, 1:7] * spd_4000) / spd_4000
    P_quant = dh_thuan.fk_batch(np.radians(q_quant))
    cs_q = CubicSpline(pts[:, 0], P_quant, bc_type="clamped")
    P_ref = cs_q(sim["intra_times"])
    P_sim = dh_thuan.fk_batch(np.radians(sim["intra_pulses"] / spd_4000[None, :]))
    rms_um = float(np.sqrt(np.mean(np.sum((P_sim - P_ref) ** 2, axis=1)))) * 1000.0
    assert rms_um < 5.0, f"5 ms (200 Hz) Q17.46 intra-segment RMS {rms_um:.3f} um >= 5.0 um"


def test_realtime_hmi_2mbps_queue64_5ms_pvt_and_diagnostic_display():
    """Verify headless realtime.py HMI: 2000000 baud, QUEUE_CAP==64, 5 ms (200 Hz) PVT dt, and DIAGNOSTIC (0x0A) display."""
    import realtime
    from modules import protocol

    root = realtime.create_root()
    root.withdraw()
    app = realtime.App(root)
    try:
        assert realtime.QUEUE_CAP == 64
        assert app.link.QUEUE_CAP == 64
        assert app.link.queue_cap == 64
        assert tuple(realtime.SUPPORTED_BAUDS) == (460800, 921600, 2000000)
        assert tuple(app.baud_selector["values"]) == ("460800", "921600", "2000000")

        dt_values = tuple(app.pvt_dt_selector["values"])
        assert "5 ms (200 Hz)" in dt_values
        assert "10 ms (100 Hz)" in dt_values

        dt_set = app.set_pvt_dt_ms("5 ms (200 Hz)")
        assert dt_set == pytest.approx(0.005)
        assert app._get_pvt_dt_s() == pytest.approx(0.005)

        # Verify set_pvt_dt_ms is locked while motion is active
        app.running = True
        try:
            dt_locked = app.set_pvt_dt_ms("10 ms (100 Hz)")
            assert dt_locked == pytest.approx(0.005)
        finally:
            app.running = False

        # V2: protocol.parse_rx_diagnostics cordic_ok + supervisor_max_hz + _format_silicon_perf_text CORDIC: OK / ERR
        def _pack_diag(brr_val: int, sup_word: int = 1000) -> bytes:
            return struct.pack(
                "<10I16s16I",
                100, 0, 0, 0, 0, 500, brr_val, 0, 0, 0,
                b"\x00" * 16,
                1, 1,
                0x31524650, 1234, 100, 1500, 2500, 4400, 550000000, sup_word,
                0x32524650, 1, 10, 20, 5, 5,
            )

        diag_pl_ok = _pack_diag(275 | 0x80000000)
        diag_pl_err = _pack_diag(275 | 0x40000000)
        diag_pl_none = _pack_diag(275)
        diag_d = protocol.parse_rx_diagnostics(diag_pl_ok)
        assert "isr_cpu_pct" in diag_d and "dma_fill_cpu_pct" in diag_d and "supervisor_cpu_pct" in diag_d
        assert diag_d["supervisor_max_hz"] == 1000
        diag_peak = protocol.parse_rx_diagnostics(_pack_diag(275 | 0x80000000, sup_word=(2000 << 16) | 1000))
        assert diag_peak["supervisor_hz"] == 1000 and diag_peak["supervisor_max_hz"] == 2000
        assert diag_d["usart1_brr"] == 275 and diag_d["cordic_ok"] is True
        assert protocol.parse_rx_diagnostics(diag_pl_err)["cordic_ok"] is False
        assert protocol.parse_rx_diagnostics(diag_pl_none)["cordic_ok"] is None
        assert "CORDIC: ERR" in app._format_silicon_perf_text(protocol.parse_rx_diagnostics(diag_pl_err), active_baud=921600)

        app.app_version = 30
        app._active_baud_rate = 2000000
        app.events.put((protocol.DIAGNOSTIC, 0, diag_pl_ok, 1.0))
        app._poll()

        hw_txt = app.hw_diagnostic_var.get()
        assert "H723 @ 550 MHz" in hw_txt
        assert "4400 cyc" in hw_txt
        assert "8.0 µs" in hw_txt
        assert "ISR CPU" in hw_txt
        assert "2,000,000 bps" in hw_txt
        assert "CORDIC: OK" in hw_txt
        assert app.last_diagnostic["fill_max_cycles"] == 4400

        # V2: CP2102 simulated baudrate rejection preserves/restores previous baud without Split-Brain
        class _Cp2102MockPort:
            is_open = True
            def __init__(self):
                self._baud = 921600
                self.written = bytearray()
            @property
            def baudrate(self):
                return self._baud
            @baudrate.setter
            def baudrate(self, val):
                if int(val) > 921600:
                    raise ValueError("CP2102 max 921600 bps")
                self._baud = int(val)
            def write(self, data):
                self.written.extend(data)
                return len(data)
            def close(self):
                self.is_open = False

        cp_port = _Cp2102MockPort()
        app.link.port = cp_port
        app.link.active_baud = 921600
        app._active_baud_rate = 921600
        app.baud_rate.set("2000000")
        res_sw = app._request_baud_switch(2000000, prev_baud=921600)
        assert res_sw is None
        assert cp_port.baudrate == 921600
        assert app.baud_rate.get() == "921600"
        assert len(cp_port.written) == 0
        app.link.port = None

        # V2: _apply_manual_timing preserves dt_s=0.005 (dt_slots == 2000)
        app.set_motor_ppr("4000")
        app.apply_safe_nema23_45v_limits(validate_now=False)
        app.use_pvt_var.set(True)
        app.use_zvd_var.set(True)
        app.use_toppra_var.set(True)
        app.set_pvt_dt_ms("5 ms (200 Hz)")
        app.raw_d2 = {
            "worksheet": "XZ",
            "xyz_columns": ("X", "Y", "Z"),
            "removed_duplicate_rows": [],
            "input_P": np.array([[360.0, 0.0, 290.0], [400.0, 0.0, 290.0], [430.0, 0.0, 310.0]], dtype=np.float64),
            "input_RPY": np.tile([180.0, 0.0, 0.0], (3, 1)),
            "input_rows": np.array([2, 3, 4], dtype=np.int64),
        }
        app.entry_t_d1.delete(0, "end")
        app.entry_t_d1.insert(0, "4.0")
        app.entry_t_d2.delete(0, "end")
        app.entry_t_d2.insert(0, "4.0")
        app.entry_t_d3.delete(0, "end")
        app.entry_t_d3.insert(0, "4.0")
        app._apply_manual_timing()
        assert app.pvt_segments and all(seg[0] == 2000 for seg in app.pvt_segments)
        assert app._motion_mode_info["pvt_dt_ms"] == pytest.approx(5.0)

        # V2: queue display label shows /64 during active PVT stream with clamped queued=31
        app.running = True
        app._active_stream_cmd_kind = realtime.PVT
        app.link.stream_cmd_kind = realtime.PVT
        app.link.stream_segments = app.pvt_segments
        app.link.stream_index = 48
        app.link.stream_queued = 31
        app.link._est_pvt_queued = 47.0
        app.link.queue_cap = 64
        app.link.stream_error = None
        app.link.stream_done = False
        app._pump()
        assert "/64" in app.traj_label.cget("text")
        assert "≥31 (~47)/64" in app.traj_label.cget("text")
        app.running = False
        app.link.cancel_stream()
    finally:
        try:
            app._close()
        except Exception:
            try:
                root.destroy()
            except Exception:
                pass


def _resolve_arm_gcc_tool(tool_exe: str) -> Path:
    bat_text = (_ENCODER_DIR / "build_stm32.bat").read_text(encoding="utf-8", errors="ignore")
    m_gcc = re.search(r'set\s+"GCC_DIR=([^"]+)"', bat_text)
    cand = Path(m_gcc.group(1)) / tool_exe if m_gcc else None
    if cand is not None and cand.is_file():
        return cand
    found = shutil.which(tool_exe) or shutil.which(tool_exe.removesuffix(".exe"))
    assert found, f"{tool_exe} not found"
    return Path(found)


def test_encoder_elf_nm_and_bin_size_invariants():
    """Verify Debug/ENCODER.elf via arm-none-eabi-nm -S (cross-checked with ENCODER.map), linker stack >= 0x2000, and ENCODER.bin < 128 KB."""
    nm_exe = _resolve_arm_gcc_tool("arm-none-eabi-nm.exe")
    assert _ELF_PATH.is_file(), f"Missing {_ELF_PATH}"
    assert _ELF_PATH.stat().st_mtime >= _MAIN_C_PATH.stat().st_mtime, "ENCODER.elf is older than main.c!"
    bin_path = _ENCODER_DIR / "Debug" / "ENCODER.bin"
    assert bin_path.is_file(), f"Missing {bin_path}"
    bin_size = bin_path.stat().st_size
    assert 0 < bin_size < 131072, f"ENCODER.bin size {bin_size} >= 131072 bytes (128 KB)"

    ld_text = _LD_PATH.read_text(encoding="utf-8", errors="ignore")
    m_stk = re.search(r"_Min_Stack_Size\s*=\s*0x([0-9a-fA-F]+)\s*;", ld_text)
    assert m_stk is not None and int(m_stk.group(1), 16) >= 0x2000, "_Min_Stack_Size must be >= 0x2000"

    res = subprocess.run([str(nm_exe), "-S", "-n", str(_ELF_PATH)], capture_output=True, text=True, timeout=30, check=True)
    syms: dict[str, int] = {}
    sizes: dict[str, int] = {}
    for line in res.stdout.splitlines():
        parts = line.split()
        if len(parts) == 3:
            try:
                syms[parts[2]] = int(parts[0], 16)
            except ValueError:
                continue
        elif len(parts) >= 4:
            try:
                syms[parts[3]] = int(parts[0], 16)
                sizes[parts[3]] = int(parts[1], 16)
            except ValueError:
                continue

    for req in (
        "_sitcm",
        "_eitcm",
        "dtcm_vector_table",
        "_sdtcm",
        "_edtcm",
        "_end",
        "_estack",
        "step_wave",
        "dma_reset",
        "bench_sink",
        "rx_ring",
        "tx_ring",
        "uart_tx_dma_buf",
        "ctrl_tx_ring",
        "dma_fill_half_pvt",
        "DMA1_Stream4_IRQHandler",
        "EXTI0_IRQHandler",
        "TIM6_DAC_IRQHandler",
        "stop_now",
        "dma_quiesce",
        "robot_crc16_hw",
    ):
        assert req in syms, f"Symbol {req!r} missing from ENCODER.elf"

    assert 0x00000400 <= syms["_sitcm"] < syms["_eitcm"] < 0x00010000
    assert syms["_sitcm"] == 0x00000400
    for itcm_fn in (
        "dma_fill_half_pvt",
        "DMA1_Stream4_IRQHandler",
        "EXTI0_IRQHandler",
        "TIM6_DAC_IRQHandler",
        "stop_now",
        "dma_quiesce",
        "robot_crc16_hw",
    ):
        assert syms["_sitcm"] <= syms[itcm_fn] < syms["_eitcm"], f"{itcm_fn} @ 0x{syms[itcm_fn]:08x} outside .itcm_text"
        assert sizes.get(itcm_fn, 0) > 0, f"{itcm_fn} has 0 size in nm -S"

    assert 0x20000000 <= syms["_sdtcm"] < syms["_edtcm"] <= syms["_end"] < syms["_estack"] == 0x20020000
    assert syms["dtcm_vector_table"] == 0x20000000
    assert (syms["dtcm_vector_table"] & 0x3FF) == 0
    assert syms["_end"] > syms["dtcm_vector_table"] + 0x2000

    for dma_sym in ("step_wave", "dma_reset", "bench_sink", "rx_ring", "tx_ring", "uart_tx_dma_buf", "ctrl_tx_ring"):
        addr = syms[dma_sym]
        assert 0x30000000 <= addr < 0x30008000, f"DMA buffer {dma_sym} @ 0x{addr:08x} outside D2 SRAM1 [0x30000000, 0x30008000)"

    map_text = _MAP_PATH.read_text(encoding="utf-8", errors="ignore")
    for map_sym in ("_sitcm", "_eitcm", "_sdtcm", "_edtcm", "_end", "_estack"):
        m_map = re.search(rf"0x([0-9a-fA-F]+)\s+(?:PROVIDE\s*\(\s*)?{map_sym}\b", map_text)
        assert m_map is not None, f"{map_sym} missing from ENCODER.map"
        assert int(m_map.group(1), 16) == syms[map_sym], f"{map_sym} mismatch ELF vs MAP"


def test_main_c_init_primask_179_vectors_and_baud_auto_rollback():
    """Verify Motion_Init_ITCM_VTOR_And_Cache PRIMASK + 179-vector guard and 500ms baud auto-rollback."""
    src = _MAIN_C_PATH.read_text(encoding="utf-8", errors="ignore")

    assert "#define STM32H723_VECTOR_WORDS 179u" in src
    m_init = re.search(r"static\s+void\s+Motion_Init_ITCM_VTOR_And_Cache\s*\(\s*void\s*\)\s*\{.*?\n\}", src, flags=re.S)
    assert m_init is not None
    init_body = m_init.group(0)
    assert "__get_PRIMASK();" in init_body
    assert "__disable_irq();" in init_body
    assert "__set_PRIMASK(init_mask);" in init_body
    assert "dtcm_vector_table[i] = (i < STM32H723_VECTOR_WORDS) ? g_pfnVectors[i] : (uint32_t)(uintptr_t)Default_Handler;" in init_body

    assert "static volatile uint8_t baud_confirm_pending = 0u;" in src
    assert re.search(r"static\s+bool\s+command\s*\(.*?baud_confirm_pending\s*=\s*0u;", src, flags=re.S)
    assert "baud_prev_brr = prev_brr;" in src
    assert "baud_switch_ms = HAL_GetTick();" in src
    assert "baud_confirm_pending = 1u;" in src
    m_rb = re.search(
        r"if\s*\(\s*ROBOT_UNLIKELY\s*\(\s*baud_confirm_pending\s*&&\s*\(uint32_t\)\(now\s*-\s*baud_switch_ms\)\s*>=\s*500u\s*\)\s*\)\s*\{.*?\n\s*\}",
        src,
        flags=re.S,
    )
    assert m_rb is not None, "500 ms baud auto-rollback block missing in main.c"
    rb_body = m_rb.group(0)
    assert "USART1->BRR = baud_prev_brr;" in rb_body
    assert "baud_confirm_pending = 0u;" in rb_body


def _stm32_hw_crc16_rev_word_model(mv: memoryview) -> int:
    """Bit-exact model of STM32H7 CRC peripheral (POLY=0x1021, INIT=0xFFFF, 32-bit __REV(w) word feed + byte tail)."""
    crc = 0xFFFF
    n = len(mv)
    i = 0

    def _feed_byte(c: int, b: int) -> int:
        c ^= (b & 0xFF) << 8
        for _ in range(8):
            c = ((c << 1) ^ 0x1021) & 0xFFFF if (c & 0x8000) else (c << 1) & 0xFFFF
        return c

    while i + 4 <= n:
        w = int.from_bytes(mv[i : i + 4], "little")
        rev_w = int.from_bytes(w.to_bytes(4, "little"), "big")
        for shift in (24, 16, 8, 0):
            crc = _feed_byte(crc, (rev_w >> shift) & 0xFF)
        i += 4
    while i < n:
        crc = _feed_byte(crc, mv[i])
        i += 1
    return crc


def test_crc16_hw_32bit_rev_lengths_1_to_136_and_misalignments_0_to_3():
    """Verify 32-bit __REV word-fed CRC16 matches binascii.crc_hqx & protocol.crc16 for lengths 1..136 and offsets 0..3."""
    import binascii
    from modules import protocol

    src = _MAIN_C_PATH.read_text(encoding="utf-8", errors="ignore")
    assert "*(__IO uint32_t *)(&CRC->DR) = __REV(w);" in src
    assert "*(__IO uint8_t *)(&CRC->DR) = data[i];" in src

    rng = np.random.default_rng(1337)
    backing = bytearray(rng.integers(0, 256, size=144, dtype=np.uint8).tobytes())
    assert _stm32_hw_crc16_rev_word_model(memoryview(b"123456789")) == 0x29B1

    for offset in range(4):
        for length in range(1, 137):
            slice_mv = memoryview(backing)[offset : offset + length]
            raw_bytes = bytes(slice_mv)
            expected = binascii.crc_hqx(raw_bytes, 0xFFFF)
            assert _stm32_hw_crc16_rev_word_model(slice_mv) == expected
            assert protocol.crc16(raw_bytes) == expected


def test_realtime_link_pvt_queue_pacing_with_saturated_status_31():
    """Verify realtime.Link fills 32..48 PVT slots (<= 64) when STATUS is clamped at 31 and drains without stalling."""
    import queue
    import realtime
    from modules import protocol

    class _FakePort:
        is_open = True

        def __init__(self):
            self.written = bytearray()

        def write(self, data):
            self.written.extend(data)
            return len(data)

        def close(self):
            self.is_open = False

    def _make_status(uptime_ms: int, q_val: int) -> bytes:
        rq = (q_val & 0x1F) | (0x07 << 5) | (0x38 << 8)
        return struct.pack("<IBB6i6iHB", uptime_ms, 0x09, 0x00, *(0,) * 12, rq, 10)

    lnk = realtime.Link(queue.Queue())
    lnk.port = _FakePort()
    lnk.active_baud = 2000000
    lnk.queue_cap = 64
    lnk.start_stream([(2000, (0,) * 6, (0,) * 6, (0,) * 6)] * 120, cmd_kind=realtime.PVT)

    now = 100.0
    lnk.last_status_received = now
    lnk._service_stream(now)
    assert lnk.stream_index == 16 and lnk._est_pvt_queued == 16.0 and lnk._pending_count == 16

    for seq in list(lnk.stream_pending.keys()):
        lnk.observe_packet(protocol.ACK, seq, b"", now + 0.002)
    lnk.observe_packet(protocol.STATUS, 0, _make_status(1000, 16), now + 0.005)
    lnk._service_stream(now + 0.005)
    assert lnk.stream_index == 32 and lnk._est_pvt_queued == 32.0

    # Simulate MCU STATUS reporting saturated 5-bit clamp queued == 31
    for seq in list(lnk.stream_pending.keys()):
        lnk.observe_packet(protocol.ACK, seq, b"", now + 0.007)
    lnk.observe_packet(protocol.STATUS, 0, _make_status(1010, 31), now + 0.015)
    assert lnk._est_pvt_queued == 31.0
    lnk._service_stream(now + 0.015)
    assert 32 < lnk.stream_index <= 48
    assert 32.0 <= lnk._est_pvt_queued <= 48.0
    assert lnk._est_pvt_queued <= 64.0

    # Advance STATUS uptime (+10 ms, +40 ms) while queued stays clamped at 31 -> must drain & keep feeding <= 48
    for seq in list(lnk.stream_pending.keys()):
        lnk.observe_packet(protocol.ACK, seq, b"", now + 0.017)
    lnk.observe_packet(protocol.STATUS, 0, _make_status(1020, 31), now + 0.025)
    lnk._service_stream(now + 0.025)
    idx_after_10ms = lnk.stream_index
    assert idx_after_10ms > 48 and lnk._est_pvt_queued <= 48.0

    for seq in list(lnk.stream_pending.keys()):
        lnk.observe_packet(protocol.ACK, seq, b"", now + 0.027)
    lnk.observe_packet(protocol.STATUS, 0, _make_status(1060, 31), now + 0.065)
    lnk._service_stream(now + 0.065)
    assert lnk.stream_index > idx_after_10ms
    assert lnk._est_pvt_queued <= 48.0


def test_trajectory_4000ppr_pvt_max_step_hz_and_irregular_zvd_zero_drift():
    """Verify 4000 PPR PVT_MAX_STEP_HZ=200k cap and encode_pvt_stream(apply_zvd=True) irregular/Nyquist 0 pulse drift."""
    from modules import thong_so_robot as ts, trajectory

    spd_4000 = np.asarray(ts.steps_per_degree_for_ppr(4000.0), dtype=np.float64)
    raw_xz = {
        "worksheet": "CapTest",
        "xyz_columns": ("X", "Y", "Z"),
        "removed_duplicate_rows": [],
        "input_P": np.array([[360.0, 0.0, 290.0], [400.0, 0.0, 290.0], [430.0, 0.0, 310.0]], dtype=np.float64),
        "input_RPY": np.tile([180.0, 0.0, 0.0], (3, 1)),
        "input_rows": np.array([2, 3, 4], dtype=np.int64),
    }
    with pytest.raises(ValueError, match="200000"):
        trajectory.excel_cycle(
            "",
            spacing_mm=2.0,
            dt_s=0.005,
            steps_per_degree=spd_4000,
            max_rate=250000.0,
            max_accel=150000.0,
            allow_above_hardware=False,
            raw_data=raw_xz,
            pulses_per_rev=4000.0,
        )

    rates_4k = [r * 4000.0 for r in ts.SAFE_MOTOR_RPS_45V]
    acc_4k = [a * 4000.0 for a in ts.SAFE_MOTOR_ACCEL_RPS2_45V]
    pts = np.asarray(
        trajectory.excel_cycle(
            "",
            spacing_mm=2.0,
            dt_s=0.005,
            steps_per_degree=spd_4000,
            max_rate=rates_4k,
            max_accel=acc_4k,
            allow_above_hardware=True,
            raw_data=raw_xz,
            enable_toppra=True,
            enable_zvd=True,
            pulses_per_rev=4000.0,
        ),
        dtype=np.float64,
    )
    segs = trajectory.to_pvt_segments(pts, spd_4000)
    for dt_sl, dp_t, _, _ in segs:
        for dp_i in dp_t:
            assert abs(int(dp_i)) * 400000 <= 200000 * int(dt_sl)

    # Irregular dt + dt > Nyquist (dt = 0.04s > 1/(2.35*16.6) = 0.0256s) with apply_zvd=True -> 0 pulse drift
    t_irr = np.array([0.0, 0.015, 0.055, 0.090, 0.130, 0.165, 0.200], dtype=np.float64)
    q_irr = np.tile(ts.Q_HOME_DO, (len(t_irr), 1))
    q_irr[:, 1] += np.array([0.0, 0.4, 1.0, 1.3, 0.9, 0.3, 0.0])
    enc_irr = trajectory.encode_pvt_stream(np.column_stack((t_irr, q_irr)), spd_4000, apply_zvd=True, max_rate=rates_4k)
    assert np.array_equal(np.sum([s[1] for s in enc_irr["pvt_segments"]], axis=0), np.zeros(6, dtype=np.int64))

    enc_nyq = trajectory.encode_pvt_stream(q_irr, spd_4000, dt_frame=0.040, apply_zvd=True, max_rate=rates_4k)
    assert np.array_equal(np.sum([s[1] for s in enc_nyq["pvt_segments"]], axis=0), np.zeros(6, dtype=np.int64))


def test_itcm_handlers_objdump_zero_flash_veneers():
    """Verify arm-none-eabi-objdump disassembly of ITCM hot handlers has zero __HAL_GetTick_veneer / Flash calls."""
    nm_exe = _resolve_arm_gcc_tool("arm-none-eabi-nm.exe")
    objdump_exe = _resolve_arm_gcc_tool("arm-none-eabi-objdump.exe")
    nm_res = subprocess.run([str(nm_exe), "-S", "-n", str(_ELF_PATH)], capture_output=True, text=True, timeout=30, check=True)
    syms: dict[str, int] = {}
    sizes: dict[str, int] = {}
    for line in nm_res.stdout.splitlines():
        parts = line.split()
        if len(parts) == 3:
            try:
                syms[parts[2]] = int(parts[0], 16)
            except ValueError:
                continue
        elif len(parts) >= 4:
            try:
                syms[parts[3]] = int(parts[0], 16)
                sizes[parts[3]] = int(parts[1], 16)
            except ValueError:
                continue

    sitcm, eitcm = syms["_sitcm"], syms["_eitcm"]
    forbidden = ("veneer", "HAL_GetTick", "memcpy", "memmove", "memchr", "memset", "uldivmod")
    for fn in ("TIM6_DAC_IRQHandler", "DMA1_Stream4_IRQHandler", "robot_feed"):
        start, sz = syms[fn], sizes[fn]
        dis = subprocess.run(
            [str(objdump_exe), "-d", f"--start-address={hex(start)}", f"--stop-address={hex(start + sz)}", str(_ELF_PATH)],
            capture_output=True, text=True, timeout=30, check=True,
        ).stdout
        for bad_tok in forbidden:
            assert bad_tok not in dis, f"{fn} disassembly contains forbidden Flash/lib call {bad_tok!r}"
        for m_bl in re.finditer(r"\bbl(?:\.w)?\s+([0-9a-fA-F]+)\s+<([^>]+)>", dis):
            tgt_addr = int(m_bl.group(1), 16)
            assert sitcm <= tgt_addr < eitcm, f"{fn} calls out-of-ITCM symbol {m_bl.group(2)} @ {hex(tgt_addr)}"


def test_quintic_transition_30ms_matches_main_c_integer_division_no_nack7():
    """Verify _quintic_transition at dt=30ms satisfies main.c integer-division ROBOT_MOVE allowance (0 NACK 7)."""
    from modules import thong_so_robot as ts, trajectory

    rng = np.random.default_rng(42)
    q_min = np.asarray(ts.Q_MIN_DO, dtype=np.float64) + 1.0
    q_max = np.asarray(ts.Q_MAX_DO, dtype=np.float64) - 1.0
    start = np.asarray(ts.Q_HOME_DO, dtype=np.float64)
    for ppr in (400.0, 4000.0):
        spd = np.asarray(ts.steps_per_degree_for_ppr(ppr), dtype=np.float64)
        for trial in range(40):
            target = np.clip(start + rng.uniform(-30.0, 30.0, size=6), q_min, q_max)
            _, segs = trajectory._quintic_transition(start, target, spd, 50000.0, 20000.0, interval_us=30000)
            prev = np.rint(start * spd).astype(np.int64)
            prev_rate = [0] * 6
            for seg_idx, (dt_us, tgt) in enumerate(segs):
                dt_i = int(dt_us)
                allowance = (20000 * dt_i) // 1000000 + 1000000 // dt_i
                for ax in range(6):
                    signed_d = int(tgt[ax]) - int(prev[ax])
                    d = abs(signed_d)
                    rate_mag = (d * 1000000) // dt_i if d else 0
                    new_rate = -rate_mag if signed_d < 0 else rate_mag
                    assert abs(new_rate - prev_rate[ax]) <= allowance, (
                        f"NACK 7 (ppr={ppr}, trial={trial}, seg={seg_idx}, ax={ax}): "
                        f"|{new_rate} - {prev_rate[ax]}| > {allowance}"
                    )
                    prev_rate[ax] = new_rate
                prev = tgt
            assert all(abs(r) <= (20000 * int(segs[-1][0])) // 1000000 + 1000000 // int(segs[-1][0]) for r in prev_rate)

