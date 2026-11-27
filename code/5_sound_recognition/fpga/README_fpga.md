# Sound recognition on the Boolean Board

Target: Real Digital Boolean Board (xc7s50csga324-1), INMP441 on the Pmod header
(pins from `constraints/mic_level_boolean.xdc`: SCK T6, WS T5, SD T4 or R7 via sw[3]),
UART TX on U11.

## Stages

| Stage | Top module | What it does | Status |
|---|---|---|---|
| 1 | `mic_level_top` | mic alive check, LED level bar | built |
| 2 | `audio_stream_top` | raw 24-bit audio to PC over UART (2 Mbaud) | simulated (PASS), built |
| 3 | (next) | features on the FPGA (FFT, 16 bands, ZCR, RMS) | planned |
| 4 | (next) | nearest-class-mean classifier on the FPGA, LEDs + UART label | planned |

Stage 2 exists to record **training data with the INMP441 itself**. The current models were
trained on laptop-mic recordings, and the absolute band levels on this mic will be different.

## Stage 2: stream audio to the PC

Build, simulate, program (from `fpga/`):

```bash
source /opt/Xilinx/2025.2/Vivado/settings64.sh
vivado -mode batch -source scripts/build_audio_stream.tcl
vivado -mode batch -source scripts/program_board.tcl -tclargs build/audio_stream/audio_stream_top.bit
```

Simulation (xsim, ~15 s):

```bash
mkdir -p /tmp/sim && cd /tmp/sim
xvlog <fpga>/rtl/inmp441_i2s_master_rx.v <fpga>/rtl/uart_tx.v <fpga>/rtl/sync_fifo.v \
      <fpga>/rtl/audio_stream_top.v <fpga>/tb/tb_audio_stream_top.v
xelab tb_audio_stream_top -s tb && xsim tb -R
```

Board LEDs: led0 blinks ~1.5 Hz while streaming, led1 = FIFO overflow (should stay off),
led2-4 = level (~-48 / -36 / -24 dBFS peak).

Packet format: `A5 5A seq` + 128 x 3 bytes (24-bit signed, little endian), 375 packets/s.

PC side (from `5_sound_recognition/`, using the `sp_proj` venv):

```bash
python fpga_audio.py ports                            # find the board's UART
python fpga_audio.py level                            # check the mic level
python fpga_audio.py record-class clap --seconds 15   # -> data_board/clap/clap01.wav, clap02.wav, ...
python fpga_audio.py record-class water_flow --seconds 15
python fpga_audio.py record-class paper_crumble --seconds 15
python sound_monitor.py train data_board/ --log --out model_board_log.npz
python fpga_audio.py live --model model_board_log.npz
```

Add `--port /dev/ttyUSBx` after the command if the port isn't picked automatically. The
Boolean board's FTDI chip shows two ports; the UART is normally the second one.
If you get "permission denied", your user must be in the `dialout` group (it is).

The INMP441 is much quieter in dBFS than a laptop mic with AGC. If `live` says `silence`
all the time, check `level` and lower `--gate` (0.005 = -46 dBFS RMS).
