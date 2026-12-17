#!/usr/bin/env python3
"""
probe_test.py — read probe strings from the board after flash.

Usage:
  python3 probe_test.py                        # auto-detect ST-LINK VCP
  python3 probe_test.py /dev/cu.usbmodem1203   # explicit port
"""
import sys
import time
import glob

def find_port():
    candidates = glob.glob('/dev/cu.usbmodem*') + glob.glob('/dev/ttyACM*')
    if not candidates:
        return None
    return candidates[0]

port_name = sys.argv[1] if len(sys.argv) > 1 else find_port()
if not port_name:
    print("No serial port found. Plug in the board or pass the port as an argument.")
    sys.exit(1)

print(f"Opening {port_name} @ 115200 ...")

try:
    import serial
except ImportError:
    print("pyserial not installed. Run: pip3 install pyserial")
    sys.exit(1)

port = serial.Serial(port_name, 115200, timeout=0.1, dsrdtr=False, rtscts=False)
port.dtr = False
print("Port open. Listening for 10 s — no reset needed (heartbeat every 1 s).\n")

deadline = time.monotonic() + 10.0
buf = b""
while time.monotonic() < deadline:
    chunk = port.read(256)
    if chunk:
        buf += chunk

port.close()

if not buf:
    print("RESULT: 0 bytes received in 10 s")
    print()
    print("  UART TX is not reaching the PC at all. Possible causes:")
    print("  1. Board stuck in Error_Handler (bad init) — LED not blinking?")
    print("  2. BSP_COM_Init clobbered huart2 — try removing BSP_COM_Init call")
    print("  3. Hardware issue — PA2 not wired through ST-LINK to USB VCP")
else:
    text = buf.decode('ascii', errors='replace')
    print(f"RESULT: {len(buf)} bytes received:")
    print("  raw :", buf[:80])
    print()

    has_boot  = b"SCOPE_BOOT" in buf
    has_cal   = b"CAL_DONE"   in buf
    has_dma   = b"DMA_START"  in buf
    has_alive = b"ALIVE"      in buf

    if not has_boot and not has_alive:
        print("  ✗  No SCOPE_BOOT and no ALIVE")
        print("     → Either UART TX is broken or board stuck before USER CODE BEGIN 2")
        print("       Check BSP_COM_Init conflict (see below)")
    elif has_boot and not has_cal:
        print("  ✓  SCOPE_BOOT received")
        print("  ✗  CAL_DONE missing  → HAL_ADCEx_Calibration_Start is HANGING")
        print("     Fix: check ADC2 clock (RCC_ADC12CLKSOURCE_SYSCLK) and voltage regulator boost")
    elif has_cal and not has_dma:
        print("  ✓  SCOPE_BOOT + CAL_DONE received")
        print("  ✗  DMA_START missing → HAL_ADC_Start_DMA hung or errored")
    elif has_dma and not has_alive:
        print("  ✓  Boot sequence complete (SCOPE_BOOT / CAL_DONE / DMA_START all seen)")
        print("  ✗  No ALIVE heartbeat → board stuck before while(1) loop")
    elif has_alive and not has_dma:
        print("  ✗  Boot probes missing but ALIVE seen")
        print("     → Board was already past boot when port opened (expected if reflashing)")
        print("     → UART TX IS working from the while loop")
        print("     → Probe: does ALIVE stop appearing? If yes, DMA callback or buf_ready issue")
        alive_count = buf.count(b"ALIVE")
        print(f"     → ALIVE count in 10 s window: {alive_count}")
    elif has_alive and has_dma:
        print("  ✓  All boot probes received + ALIVE heartbeat running")
        print(f"     ALIVE count: {buf.count(b'ALIVE')}")
        print("     → UART TX is working. DMA callback (buf_ready) never fires.")
        print("     Check: stm32g4xx_it.c has DMA1_Channel1_IRQHandler → HAL_DMA_IRQHandler(&hdma_adc2)")
        print("     Check: TIM6 TRGO connected to ADC2 external trigger (ADC_EXTERNALTRIG_T6_TRGO)")
    else:
        print("  received:", text[:200])

print()
print("Full buffer:", repr(buf[:300]))
