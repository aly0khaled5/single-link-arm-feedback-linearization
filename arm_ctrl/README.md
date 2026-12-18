# Single-link arm – trajectory tracking on a Raspberry Pi 4 (no ESP32)

Everything runs on the Pi, in C with POSIX threads:

| Thread | Priority | Job |
|---|---|---|
| encoder | SCHED_FIFO 85 | sums the quadrature edges that the **kernel** decodes (`rotary-encoder` overlay) |
| control | SCHED_FIFO 80 | 200 Hz: angle, velocity, trajectory, computed-torque law, state machine, faults, PWM |
| logger | normal | CSV log, state messages, RMS / max error after every trajectory |
| main | normal | commands typed by you, or a script file |

Where the ESP32 used to be:

- **Encoder:** the kernel decodes it in interrupts, so no counts are lost even if Linux delays our program.
- **PWM:** the Pi's hardware PWM (GPIO18) replaces the ESP32's LEDC PWM.
- **Faults:** the "no UART update for 50 ms" fault became a control-loop deadline fault and an encoder-event-loss fault. The over-current fault (no shunt) is detected as a **stall**: high command and no motion.

---

## 1. Wiring (Raspberry Pi 4 + L298N + GA25-370)

| From | To | Pi header pin |
|---|---|---|
| GPIO18 (hardware PWM) | L298N **ENA** (take the ENA jumper off) | pin 12 |
| GPIO25 | L298N **IN1** | pin 22 |
| GPIO24 | L298N **IN2** | pin 18 |
| GPIO17 | encoder **A** | pin 11 |
| GPIO27 | encoder **B** | pin 13 |
| 3.3 V | encoder **VCC** (3.3 V, so no level shifter is needed) | pin 1 |
| GND | encoder GND (black wire), direct | pin 6 |
| GND | breadboard ground rail | pin 14 |
| L298N GND terminal | breadboard ground rail (common ground with the Pi) | – |
| L298N OUT1 / OUT2 | motor + / motor − (red / white) | – |
| 12 V supply + / − | L298N +12V / GND, with a 470 µF capacitor across them | – |

All Pi GND pins are connected inside the Pi, so pin 6 (encoder) and pin 14 (ground rail) share one ground with the L298N and the 12 V supply. This is the layout tested on 2026-12-16.

- **Pi power:** use its own USB-C supply. Do **not** power the Pi from the L298N 5 V pin.
- **L298N 5 V jumper:** leave it on (12 V input).
- **Motor wire colors:** check them against your seller's sheet. The usual GA25 colors are red/white = motor, blue = encoder VCC, black = GND, yellow = A, green = B. The two motor wires show a few ohms to ~20 Ω between them on a multimeter.

## 2. One-time Pi setup

Check the OS version first (`cat /etc/os-release`). On Bookworm or newer the file is `/boot/firmware/config.txt`; older versions use `/boot/config.txt`. Add these lines to the end:

```
dtparam=audio=off
dtoverlay=pwm,pin=18,func=2
dtoverlay=rotary-encoder,pin_a=17,pin_b=27,relative_axis=1,steps-per-period=4
gpio=23,24=op,dl
gpio=17,27=ip,pu
```

- **`dtoverlay=pwm,...`:** hardware PWM0 on GPIO18. Audio is turned off because it shares the PWM hardware.
- **`dtoverlay=rotary-encoder,...`:** the kernel counts every A/B edge (×4 decoding).
- **`gpio=23,24=op,dl`:** IN1/IN2 are driven low from boot, so the motor is off before the program runs.
- **`gpio=17,27=ip,pu`:** pull-ups on the encoder inputs.

```
sudo nano /boot/firmware/config.txt     # paste the lines above, Ctrl-O, Enter, Ctrl-X
sudo reboot
```

After the reboot, check that the encoder device and the PWM exist:

```
grep -i -A4 rotary /proc/bus/input/devices
ls /sys/class/pwm/
```

You should see an input device with `rotary` in its name, and a `pwmchip0`.

## 3. Copy, build, test

1. **Copy** this folder to the Pi, either over Wi-Fi/Ethernet with `scp -r arm_ctrl <user>@<pi-ip>:~/`, or with a USB stick.
2. **Build** on the Pi:

```
cd ~/arm_ctrl
make clean && make
```

3. **Test in simulation** (no hardware needed). This should print a tracking result under 1°:

```
./armctl --sim < scripts/demo.txt
```

4. **Run on the hardware.** `sudo` is needed for real-time priority and the PWM:

```
sudo ./armctl                  # interactive, type 'help'
sudo ./armctl < scripts/demo.txt
```

Every run writes `logs/run_<date>_<time>.csv`. Ctrl-C or `quit` always turns the motor off.

## 4. Calibration on the hardware (in this order)

1. **Encoder, 12 V supply OFF.**
   - Run `sudo ./armctl` and type `status` while you turn the arm by hand. `count` should change smoothly.
   - Turn the arm **exactly one revolution**. `|count|` is `counts_per_rev`. Put it in `arm.conf`.
   - Choose your positive direction. If lifting the arm that way reads negative, set `enc_invert = 1`.
2. **Motor direction, 12 V ON.**
   - Type `start` and keep the arm hanging still until "homing complete".
   - Then type `step 0.8 0.5`. The angle must go **positive**. If it goes negative, set `motor_invert = 1`.
3. **Dead zone.**
   - From hanging, try `step 0.2 1`, `step 0.3 1`, … (type `start` before each one).
   - The largest voltage that does **not** move the arm is about `u_deadzone`.
4. **Arm mass and center of mass.**
   - Weigh the arm with its weights (m), and find its center of mass by balancing it on a pencil (l = distance from the shaft).
   - mgl = m · 9.81 · l. Put it in `arm.conf`.
5. **Identify J, b, K and friction (experiment E1).**
   - Run two open-loop steps of different size and fit the model on your laptop:

```
sudo ./armctl < scripts/e1_step.txt                     # 1 V step; edit the file for 0.7 V, run again
python tools/identify.py --mgl 0.045 logs/run_A.csv logs/run_B.csv
```

   - Paste the printed `J`, `b`, `K` and `u_deadzone` into `arm.conf`.
   - A step bigger than mgl/K takes the arm over the top. The 130° angle fault turns the motor off if that happens.
6. **Gains.**
   - Start with `wn = 16`. If the arm buzzes or chatters, lower it (12, 10). If tracking is loose, raise it (20).

## 5. Experiments (report Table VII)

| # | Script | What it does |
|---|---|---|
| E1 | `scripts/e1_step.txt` | open-loop step (identification) |
| E2/E3 | `scripts/e2_e3_quintic.txt` | quintic 0→90° in 1 s with FL, FL without feed-forward, PD |
| E4/E5 | `scripts/e4_e5_sine.txt` | sines 0.25–1.5 Hz (all feasible with the identified model; tested on hardware 2026-12-16) |
| E7 | `scripts/e7_waypoints_fault.txt` | report Fig. 7 sequence: waypoints → Holding → new trajectory → fault → reset |
| demo | `scripts/demo.txt` | 0 → 90 → 0°, 1 s per segment (hardware sheet example) |

The program prints the RMS error, max |error| and peak |u| after every trajectory: these are the "Measured" column. For the measured-vs-simulated figure (Fig. 8), run the same script with `--sim` and overlay both logs:

```
python tools/plot_log.py logs/run_HW.csv --sim logs/run_SIM.csv
```

The Python tools need `pip install numpy scipy matplotlib`. Run them on the laptop or the Pi.

## 6. Commands

```
start | stop | reset | quit | status | config | zero | fault
mode fl|flnoff|fli|pd
quintic <deg> <T>        wp <T> <deg> [deg ...]        sine <A_deg> <f_Hz> <cycles>
step <V> <T>             demo                          disturb <Nm>   (simulation only)
sleep <s>                wait <Idle|Homing|Tracking|Holding|Fault> [timeout_s]
```

Angles are measured from the hanging position. A trajectory starts at the current reference, which is 0 right after homing. `start` → **Homing**: the motor is off; let the arm hang straight down and still for 0.5 s, and the encoder is zeroed.

## 7. Wi-Fi: Pi times out on an iPhone hotspot

1. **iPhone hotspot settings.** Settings → Personal Hotspot:
   - Turn on **Maximize Compatibility** (2.4 GHz, WPA2).
   - Keep that screen **open** while the Pi connects. Otherwise the iPhone stops advertising the hotspot.
2. **Plain-ASCII hotspot name.** Rename the iPhone (Settings → General → About → Name) to something like `TeamPhone`, with no apostrophe, spaces or emoji. The default name "Someone’s iPhone" has a curly apostrophe that often breaks the connection. Use a password with letters and digits only.
3. **Wi-Fi country.** On the Pi, run `sudo raspi-config` → Localisation Options → WLAN Country → **EG**.
4. **Connect:**

```
sudo nmcli dev wifi rescan
nmcli dev wifi list                                   # the hotspot must be listed
nmcli connection show                                  # delete an old failed profile:
sudo nmcli connection delete "<old name>"
sudo nmcli dev wifi connect "TeamPhone" password "yourpassword"
```

5. **If it still times out,** force WPA2 and 2.4 GHz, and look at the log:

```
sudo nmcli connection modify "TeamPhone" wifi-sec.key-mgmt wpa-psk 802-11-wireless.band bg
sudo nmcli connection up "TeamPhone"
journalctl -u NetworkManager -b --no-pager | tail -40
```

6. **Find the Pi.** Run `hostname -I` on the Pi; the address is `172.20.10.x`. Then, from the laptop on the same hotspot:

```
ssh <user>@172.20.10.x
```

No hotspot needed: connect the Pi to the laptop with an Ethernet cable. In Windows, go to Control Panel → Network Connections → Wi-Fi adapter → Properties → Sharing → allow other users to connect through this computer's Internet connection → select Ethernet. The Pi gets a `192.168.137.x` address; find it with `arp -a`.

## 8. Changes to mention in the report

- **Hardware architecture (Fig. 1, Tables III/IV):** the Pi does everything.
  - The encoder is decoded by the Linux `rotary-encoder` driver, and the PWM is the Pi's hardware PWM at 5 kHz (the L298N is slow).
  - The control loop runs at 200 Hz with SCHED_FIFO and absolute-time sleeps.
- **FSA (Table II):** the "no UART update for 50 ms" fault is replaced by:
  - a missed control deadline (> 20 ms)
  - lost encoder events
- **Over-current:** stall detection (|u| > 6 V and |ω| < 2°/s for 0.7 s) replaces the current shunt.
- **Control law (eq. 5):**
  - The viscous term uses b·ω_d instead of b·ω (`damping_ff = 1`). With this motor the back-EMF damping b/J ≈ 37 s⁻¹ is large, and the ~10–20 ms delay of the measured velocity left several degrees of error.
  - The error dynamics become e'' + (k_d + b/J) e' + k_p e = 0, which is still linear and better damped.
  - The law also adds Coulomb friction compensation u_dz · tanh(ω_d / 5°/s).
- **Gains:** ω_n = 16 rad/s (instead of 8). The arm is light (J ≈ 10⁻³ kg m²), so a small torque error is a large acceleration error. The higher gain keeps the 20% model-error case near 2°.
- **Table V:** use the identified values from `tools/identify.py`.
