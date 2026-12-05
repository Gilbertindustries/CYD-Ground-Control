import time
from machine import Pin, UART, ADC

DEBUG = True  # set True to also print messages to USB console

# --- UART Setup ---
uart = UART(0, baudrate=115200, tx=Pin(0), rx=Pin(1), rxbuf=256)
gps_uart = UART(1, baudrate=9600, tx=Pin(8), rx=Pin(9), rxbuf=1024)

# --- Encoder pins ---
s1 = Pin(2, Pin.IN, Pin.PULL_UP)
s2 = Pin(3, Pin.IN, Pin.PULL_UP)
key = Pin(4, Pin.IN, Pin.PULL_UP)

# --- Battery & Charger ---
mosfet_pin = Pin(15, Pin.OUT)
mosfet_pin.value(1)
charger_pin = Pin(14, Pin.IN, Pin.PULL_DOWN)
adc_bat = ADC(Pin(28))
CONVERSION_FACTOR = 3.3 / 65535
DIVIDER_RATIO = 2
bat_interval = 5000
#led output
# --- LEDs ---
LED_PINS = {1: 13, 2: 12}   # LED number -> GPIO pin
#led pin13 red 
#led pin12 green
PULSE_MS = 150              # half-cycle time for each blink
leds = {}
led_state = {}
for num, gp in LED_PINS.items():
    leds[num] = Pin(gp, Pin.OUT, value=0)
    led_state[num] = {"toggles": 0, "on": False, "next": 0}
rx_buf = ""
# --- Timing constants (ms) ---
ENC_DEBOUNCE_MS = 3
KEY_DEBOUNCE_MS = 20
LONG_PRESS_MS = 600
MAX_GPS_BUF = 512

# --- State ---
last_s1_state = s1.value()
last_enc_time = time.ticks_ms()
position = 0

key_stable = 1
key_raw_last = 1
key_raw_change = time.ticks_ms()
press_start_time = 0
long_click_sent = False

last_charger_state = charger_pin.value()
last_bat_check = time.ticks_ms()

gps_buffer = ""
last_gps_msg = ""

# --- Startup LED self-test (runs once, blocking is fine here) ---

def send(msg):
    uart.write(msg.encode())
    if DEBUG:
        print(msg.strip())
def led_self_test():
    # 1. Each LED in turn
    for num in leds:
        leds[num].value(1)
        time.sleep_ms(150)
        leds[num].value(0)

    # 2. Both together, twice
    for _ in range(2):
        for num in leds:
            leds[num].value(1)
        time.sleep_ms(150)
        for num in leds:
            leds[num].value(0)
        time.sleep_ms(250)

    send("led_test_ok\n")

led_self_test()

def nmea_checksum_ok(line):
    """Validate '$....*HH'. Returns True if checksum matches."""
    star = line.rfind('*')
    if not line.startswith('$') or star == -1 or len(line) < star + 3:
        return False
    calc = 0
    for ch in line[1:star]:
        calc ^= ord(ch)
    try:
        return calc == int(line[star + 1:star + 3], 16)
    except ValueError:
        return False


def parse_lat_lon(coord_str, direction):
    """Converts NMEA DDMM.MMMM / DDDMM.MMMM to decimal degrees."""
    if not coord_str:
        return 0.0
    try:
        if direction in ('N', 'S'):
            degrees = float(coord_str[:2])
            minutes = float(coord_str[2:])
        else:
            degrees = float(coord_str[:3])
            minutes = float(coord_str[3:])
        decimal = degrees + minutes / 60.0
        if direction in ('S', 'W'):
            decimal = -decimal
        return round(decimal, 6)
    except ValueError:
        return 0.0


def handle_gps_line(line):
    global last_gps_msg
    if not (line.startswith('$GPGGA') or line.startswith('$GNGGA')):
        return
    if not nmea_checksum_ok(line):
        return
    parts = line.split('*')[0].split(',')
    if len(parts) > 8 and parts[6] not in ('', '0'):
        lat = round(parse_lat_lon(parts[2], parts[3]), 5)
        lon = round(parse_lat_lon(parts[4], parts[5]), 5)
        sats = parts[7] or '0'
        hdop = parts[8] or '0.0'
        msg = f"gps:{lat},{lon},{sats},{hdop}\n"
        if msg != last_gps_msg:
            last_gps_msg = msg
            send(msg)


send("rp_ok\n")
send("bat:charging_started\n" if last_charger_state else "bat:charge_stopped\n")
def start_pulse(num, times, now):
    """Blink LED 'num' 'times' times without blocking the loop."""
    st = led_state[num]
    st["toggles"] = times * 2 - 1   # on/off changes, ending off
    st["on"] = True
    leds[num].value(1)
    st["next"] = time.ticks_add(now, PULSE_MS)


def update_pulse(now):
    """Advance every running blink sequence. Called once per loop pass."""
    for num, st in led_state.items():
        if st["toggles"] > 0 and time.ticks_diff(now, st["next"]) >= 0:
            st["on"] = not st["on"]
            leds[num].value(1 if st["on"] else 0)
            st["toggles"] -= 1
            st["next"] = time.ticks_add(now, PULSE_MS)


def handle_cmd(line, now):
    """
    Commands from the ESP32, one per line:
      led1:on   led1:off   led1:pulse   led1:pulse:5
      led2:on   led2:off   led2:pulse   led2:pulse:5
    """
    cmd = line.strip()
    parts = cmd.split(":")
    if len(parts) < 2 or not parts[0].startswith("led"):
        return
    ident = parts[0][3:]
    if not ident.isdigit():
        return
    num = int(ident)
    if num not in leds:
        return

    action = parts[1]
    if action == "on":
        led_state[num]["toggles"] = 0
        leds[num].value(1)
    elif action == "off":
        led_state[num]["toggles"] = 0
        leds[num].value(0)
    elif action == "pulse":
        times = 3
        if len(parts) == 3 and parts[2].isdigit():
            times = max(1, min(int(parts[2]), 20))
        start_pulse(num, times, now)

while True:
    now = time.ticks_ms()

    # 1. Rotation
    current_s1_state = s1.value()
    if current_s1_state != last_s1_state:
        if current_s1_state == 0 and time.ticks_diff(now, last_enc_time) > ENC_DEBOUNCE_MS:
            last_enc_time = now
            if s2.value() == 0:
                position -= 1
            else:
                position += 1

            if position > 20:
                send("rt_max\n")
                position = 0
            elif position < -20:
                send("rt_min\n")
                position = 0
            else:
                send(f"rt:{position}\n")
        last_s1_state = current_s1_state

    # 2. Button
    raw = key.value()
    if raw != key_raw_last:
        key_raw_last = raw
        key_raw_change = now
    elif raw != key_stable and time.ticks_diff(now, key_raw_change) >= KEY_DEBOUNCE_MS:
        key_stable = raw
        if key_stable == 0:
            press_start_time = now
            long_click_sent = False
        else:
            if not long_click_sent:
                send("rt_click\n")
                position = 0

    if key_stable == 0 and not long_click_sent:
        if time.ticks_diff(now, press_start_time) > LONG_PRESS_MS:
            send("rt_long_click\n")
            position = 0
            long_click_sent = True

    # 3. Charger
    current_charger_state = charger_pin.value()
    if current_charger_state != last_charger_state:
        send("bat:charging_started\n" if current_charger_state else "bat:charge_stopped\n")
        last_charger_state = current_charger_state

    # 4. Battery every 5 s
    if time.ticks_diff(now, last_bat_check) > bat_interval:
        battery_voltage = adc_bat.read_u16() * CONVERSION_FACTOR * DIVIDER_RATIO
        send(f"bat:{battery_voltage:.2f}\n")
        last_bat_check = now

    # 5. GPS (bounded work per pass)
    n = gps_uart.any()
    if n:
        chunk = gps_uart.read(min(n, 64))
        if chunk:
            for b in chunk:
                if 32 <= b < 127 or b == 10 or b == 13:
                    gps_buffer += chr(b)
            if len(gps_buffer) > MAX_GPS_BUF and '\n' not in gps_buffer:
                gps_buffer = ""
            while '\n' in gps_buffer:
                line, gps_buffer = gps_buffer.split('\n', 1)
                handle_gps_line(line.strip())

    time.sleep_ms(1)
