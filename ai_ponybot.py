# ai_ponybot.py
# Mbits (ESP32-WROVER-B) 호환 버전

from machine import I2C, Pin, time_pulse_us
from time import sleep_ms
import math
import utime
import ustruct

# ── I2C 초기화 (Mbits: SCL=GPIO21, SDA=GPIO22) ──
i2c = I2C(0, scl=Pin(21), sda=Pin(22), freq=400000)

# ── PCA9685 레지스터 상수 ────────────────────────
PCA9685_ADDRESS = 0x40
MODE1       = 0x00
MODE2       = 0x01
PRESCALE    = 0xFE
LED0_ON_L   = 0x06
LED0_ON_H   = 0x07
LED0_OFF_L  = 0x08
LED0_OFF_H  = 0x09
ALL_LED_ON_L  = 0xFA
ALL_LED_ON_H  = 0xFB
ALL_LED_OFF_L = 0xFC
ALL_LED_OFF_H = 0xFD

RESTART = 0x80
SLEEP   = 0x10
ALLCALL = 0x01
OUTDRV  = 0x04
RESET   = 0x00


class _PWMController:
    """PCA9685 PWM 제어 클래스 (내부용)"""

    def __init__(self, i2c, address=PCA9685_ADDRESS):
        self.i2c = i2c
        self.address = address
        self.i2c.writeto(self.address, bytearray([MODE1, RESET]))
        self.set_all_pwm(0, 0)
        self.i2c.writeto(self.address, bytearray([MODE2, OUTDRV]))
        self.i2c.writeto(self.address, bytearray([MODE1, ALLCALL]))
        sleep_ms(5)

        self.i2c.writeto(self.address, bytearray([MODE1]))
        mode1 = ustruct.unpack('<B', self.i2c.readfrom(self.address, 1))[0]
        self.i2c.writeto(self.address, bytearray([MODE1, mode1 & ~SLEEP]))
        sleep_ms(5)

    def set_pwm_frequency(self, freq_hz):
        prescaleval = 25000000.0 / 4096 / freq_hz - 1.0
        prescale = int(math.floor(prescaleval + 0.5))

        self.i2c.writeto(self.address, bytearray([MODE1]))
        oldmode = ustruct.unpack('<B', self.i2c.readfrom(self.address, 1))[0]
        newmode = (oldmode & 0x7F) | 0x10
        self.i2c.writeto(self.address, bytearray([MODE1, newmode]))
        self.i2c.writeto(self.address, bytearray([PRESCALE, prescale]))
        self.i2c.writeto(self.address, bytearray([MODE1, oldmode]))
        sleep_ms(5)
        self.i2c.writeto(self.address, bytearray([MODE1, oldmode | RESTART]))

    def set_pwm_duty_cycle(self, channel, on, off):
        self.i2c.writeto(self.address, bytearray([LED0_ON_L  + 4 * channel, on & 0xFF]))
        self.i2c.writeto(self.address, bytearray([LED0_ON_H  + 4 * channel, on >> 8]))
        self.i2c.writeto(self.address, bytearray([LED0_OFF_L + 4 * channel, off & 0xFF]))
        self.i2c.writeto(self.address, bytearray([LED0_OFF_H + 4 * channel, off >> 8]))

    def set_all_pwm(self, on, off):
        self.i2c.writeto(self.address, bytearray([ALL_LED_ON_L,  on & 0xFF]))
        self.i2c.writeto(self.address, bytearray([ALL_LED_ON_H,  on >> 8]))
        self.i2c.writeto(self.address, bytearray([ALL_LED_OFF_L, off & 0xFF]))
        self.i2c.writeto(self.address, bytearray([ALL_LED_OFF_H, off >> 8]))

    def set_duty(self, channel, value):
        if not 0 <= value <= 4095:
            raise ValueError("듀티 값은 0~4095 범위여야 합니다.")
        if value == 0:
            self.set_pwm_duty_cycle(channel, 0, 4096)
        elif value == 4095:
            self.set_pwm_duty_cycle(channel, 4096, 0)
        else:
            self.set_pwm_duty_cycle(channel, 0, value)


class PonyMotor:
    """포니봇 DC 모터 제어 클래스"""

    def __init__(self, i2c, motor_channels=None, pwm_freq=50):
        self.pwm = _PWMController(i2c)
        self.pwm.set_pwm_frequency(pwm_freq)

        if motor_channels is None:
            self.motor_channels = {
                1: (7, 6),
                2: (5, 4),
                3: (2, 3),
                4: (0, 1)
            }
        else:
            self.motor_channels = motor_channels

    def move(self, motor_num, speed_percent):
        if motor_num not in self.motor_channels:
            raise ValueError("정의되지 않은 모터 번호: {}".format(motor_num))

        speed_percent = max(-100, min(100, speed_percent))
        pwm_value = int(abs(speed_percent) * 40.95)
        ch1, ch2 = self.motor_channels[motor_num]

        if speed_percent > 0:
            self.pwm.set_duty(ch1, pwm_value)
            self.pwm.set_duty(ch2, 0)
        elif speed_percent < 0:
            self.pwm.set_duty(ch1, 0)
            self.pwm.set_duty(ch2, pwm_value)
        else:
            self.pwm.set_duty(ch1, 0)
            self.pwm.set_duty(ch2, 0)

    def drive(self, direction, speed=0):
        speed = max(0, min(100, speed))
        if direction == "forward":
            for i in range(1, 5): self.move(i,  speed)
        elif direction == "backward":
            for i in range(1, 5): self.move(i, -speed)
        elif direction == "left":
            self.move(1,  speed); self.move(2,  speed)
            self.move(3, -speed); self.move(4, -speed)
        elif direction == "right":
            self.move(1, -speed); self.move(2, -speed)
            self.move(3,  speed); self.move(4,  speed)
        elif direction == "stop":
            for i in range(1, 5): self.move(i, 0)
        else:
            raise ValueError("direction: 'forward','backward','left','right','stop'")

    def mecanum(self, direction_code, speed=0):
        speed = max(0, min(100, speed))
        d = direction_code
        if   d == 7: self.move(1, speed);  self.move(2, 0);      self.move(3, speed);  self.move(4, 0)
        elif d == 9: self.move(1, 0);      self.move(2, speed);  self.move(3, 0);      self.move(4, speed)
        elif d == 4: self.move(1, speed);  self.move(2, -speed); self.move(3, speed);  self.move(4, -speed)
        elif d == 6: self.move(1, -speed); self.move(2, speed);  self.move(3, -speed); self.move(4, speed)
        elif d == 1: self.move(1, 0);      self.move(2, -speed); self.move(3, 0);      self.move(4, -speed)
        elif d == 3: self.move(1, -speed); self.move(2, 0);      self.move(3, -speed); self.move(4, 0)
        elif d == 8:
            for i in range(1, 5): self.move(i,  speed)
        elif d == 2:
            for i in range(1, 5): self.move(i, -speed)
        elif d == 5:
            for i in range(1, 5): self.move(i, 0)
        else:
            raise ValueError("direction_code: 1~9")


class PonyServo:
    """포니봇 서보모터 제어 클래스"""

    def __init__(self, pwm, min_us=600, max_us=2400, degrees=180):
        self.pwm = pwm
        self.degrees = degrees
        self.min_duty = self._us_to_duty(min_us)
        self.max_duty = self._us_to_duty(max_us)

    def _us_to_duty(self, us):
        return int(4095 * us / 20000)

    def set_angle(self, servo_num, angle):
        if not 1 <= servo_num <= 8:
            raise ValueError("서보 번호는 1~8")
        angle = max(0, min(self.degrees, angle))
        duty = int(self.min_duty + (self.max_duty - self.min_duty) * angle / self.degrees)
        self.pwm.set_duty(servo_num + 7, duty)

    def release(self, servo_num):
        if not 1 <= servo_num <= 8:
            raise ValueError("서보 번호는 1~8")
        self.pwm.set_duty(servo_num + 7, 0)


class PonySonar:
    """초음파 센서 거리 측정 (Trig=GPIO18, Echo=GPIO19)"""

    def __init__(self, timeout_us=30000):
        self.timeout = timeout_us

    def measure(self, trig_pin, echo_pin):
        trig_pin.value(0)
        utime.sleep_us(2)
        trig_pin.value(1)
        utime.sleep_us(10)
        trig_pin.value(0)

        try:
            duration = time_pulse_us(echo_pin, 1, self.timeout)
        except OSError:
            return -1

        distance = int(duration * 0.017)
        if distance < 2 or distance > 400:
            return -1
        return distance


class PonyOLED:
    """128x64 OLED 디스플레이 제어 (SSD1306, I2C)"""

    def __init__(self, i2c, addr=0x3C):
        self.i2c = i2c
        self.addr = addr
        self.width = 128
        self.height = 64
        self.pages = self.height // 8
        self.buffer = bytearray(1 + self.width * self.pages)
        self.buffer[0] = 0x40
        self.cursor_x = 0
        self.cursor_y = 0
        self.init()

    def send_cmd(self, cmd):
        self.i2c.writeto(self.addr, b'\x00' + bytes([cmd]))

    def init(self):
        cmds = [
            0xAE, 0xA4, 0xD5, 0xF0, 0xA8, 0x3F, 0xD3, 0x00,
            0x40, 0x8D, 0x14, 0x20, 0x00, 0x21, 0, 127,
            0x22, 0, 7, 0xA1, 0xC8, 0xDA, 0x12, 0x81, 0xCF,
            0xD9, 0xF1, 0xDB, 0x40, 0xA6, 0xD6, 0x00, 0xAF
        ]
        for cmd in cmds:
            self.send_cmd(cmd)
        self.clear()

    def clear(self):
        for i in range(1, len(self.buffer)):
            self.buffer[i] = 0
        self.cursor_x = 0
        self.cursor_y = 0
        self.show()

    def show(self):
        self.i2c.writeto(self.addr, self.buffer)

    def invert(self, invert=True):
        self.send_cmd(0xA7 if invert else 0xA6)

    def power(self, on=True):
        self.send_cmd(0xAF if on else 0xAE)

    def draw_pixel(self, x, y, color=1):
        if not (0 <= x < self.width and 0 <= y < self.height):
            return
        page = y // 8
        shift = y % 8
        index = 1 + x + page * self.width
        if color:
            self.buffer[index] |= (1 << shift)
        else:
            self.buffer[index] &= ~(1 << shift)

    def draw_hline(self, x, y, length, color=1):
        for i in range(length): self.draw_pixel(x+i, y, color)

    def draw_vline(self, x, y, length, color=1):
        for i in range(length): self.draw_pixel(x, y+i, color)

    def draw_rect(self, x1, y1, x2, y2, color=1):
        self.draw_hline(x1, y1, x2-x1+1, color)
        self.draw_hline(x1, y2, x2-x1+1, color)
        self.draw_vline(x1, y1, y2-y1+1, color)
        self.draw_vline(x2, y1, y2-y1+1, color)

    def draw_char(self, x, y, char, color=1):
        if not 32 <= ord(char) < 127:
            char = '?'
        idx = (ord(char) - 32) * 5
        if idx + 4 >= len(FONT_5X7):
            return
        for col in range(5):
            line = FONT_5X7[idx + col]
            for row in range(8):
                pixel_on = (line >> row) & 0x01
                self.draw_pixel(x+col, y+row, pixel_on if color else not pixel_on)
        for row in range(8):
            self.draw_pixel(x+5, y+row, 0 if color else 1)

    def draw_text(self, x, y, text, color=1):
        text = str(text)
        for i, char in enumerate(text):
            self.draw_char(x + i*6, y, char, color)

    def write_line(self, line_num, text, color=1):
        if 0 <= line_num < 8:
            self.draw_text(0, line_num*8, str(text), color)


FONT_5X7 = bytes([
    0x00,0x00,0x00,0x00,0x00, 0x00,0x00,0x5F,0x00,0x00, 0x07,0x00,0x07,0x00,0x00,
    0x14,0x7F,0x14,0x7F,0x14, 0x24,0x2A,0x7F,0x2A,0x12, 0x23,0x13,0x08,0x64,0x62,
    0x36,0x49,0x55,0x22,0x50, 0x00,0x05,0x03,0x00,0x00, 0x00,0x1C,0x22,0x41,0x00,
    0x00,0x41,0x22,0x1C,0x00, 0x14,0x08,0x3E,0x08,0x14, 0x08,0x08,0x3E,0x08,0x08,
    0x00,0x50,0x30,0x00,0x00, 0x08,0x08,0x08,0x08,0x08, 0x00,0x60,0x60,0x00,0x00,
    0x20,0x10,0x08,0x04,0x02, 0x3E,0x51,0x49,0x45,0x3E, 0x00,0x42,0x7F,0x40,0x00,
    0x42,0x61,0x51,0x49,0x46, 0x21,0x41,0x45,0x4B,0x31, 0x18,0x14,0x12,0x7F,0x10,
    0x27,0x45,0x45,0x45,0x39, 0x3C,0x4A,0x49,0x49,0x30, 0x01,0x71,0x09,0x05,0x03,
    0x36,0x49,0x49,0x49,0x36, 0x06,0x49,0x49,0x29,0x1E, 0x00,0x36,0x36,0x00,0x00,
    0x00,0x56,0x36,0x00,0x00, 0x08,0x14,0x22,0x41,0x00, 0x14,0x14,0x14,0x14,0x14,
    0x00,0x41,0x22,0x14,0x08, 0x02,0x01,0x51,0x09,0x06, 0x32,0x49,0x79,0x41,0x3E,
    0x7E,0x11,0x11,0x11,0x7E, 0x7F,0x49,0x49,0x49,0x36, 0x3E,0x41,0x41,0x41,0x22,
    0x7F,0x41,0x41,0x22,0x1C, 0x7F,0x49,0x49,0x49,0x41, 0x7F,0x09,0x09,0x09,0x01,
    0x3E,0x41,0x49,0x49,0x7A, 0x7F,0x08,0x08,0x08,0x7F, 0x00,0x41,0x7F,0x41,0x00,
    0x20,0x40,0x41,0x3F,0x01, 0x7F,0x08,0x14,0x22,0x41, 0x7F,0x40,0x40,0x40,0x40,
    0x7F,0x02,0x0C,0x02,0x7F, 0x7F,0x04,0x08,0x10,0x7F, 0x3E,0x41,0x41,0x41,0x3E,
    0x7F,0x09,0x09,0x09,0x06, 0x3E,0x41,0x51,0x21,0x5E, 0x7F,0x09,0x19,0x29,0x46,
    0x46,0x49,0x49,0x49,0x31, 0x01,0x01,0x7F,0x01,0x01, 0x3F,0x40,0x40,0x40,0x3F,
    0x1F,0x20,0x40,0x20,0x1F, 0x7F,0x20,0x18,0x20,0x7F, 0x63,0x14,0x08,0x14,0x63,
    0x03,0x04,0x78,0x04,0x03, 0x61,0x51,0x49,0x45,0x43, 0x00,0x7F,0x41,0x41,0x00,
    0x02,0x04,0x08,0x10,0x20, 0x00,0x41,0x41,0x7F,0x00, 0x04,0x02,0x01,0x02,0x04,
    0x40,0x40,0x40,0x40,0x40, 0x00,0x01,0x02,0x04,0x00, 0x20,0x54,0x54,0x54,0x78,
    0x7F,0x48,0x44,0x44,0x38, 0x38,0x44,0x44,0x44,0x20, 0x38,0x44,0x44,0x48,0x7F,
    0x38,0x54,0x54,0x54,0x18, 0x08,0x7E,0x09,0x01,0x02, 0x0C,0x52,0x52,0x52,0x3E,
    0x7F,0x08,0x04,0x04,0x78, 0x00,0x44,0x7D,0x40,0x00, 0x20,0x40,0x44,0x3D,0x00,
    0x7F,0x10,0x28,0x44,0x00, 0x00,0x41,0x7F,0x40,0x00, 0x7C,0x04,0x18,0x04,0x78,
    0x7C,0x08,0x04,0x04,0x78, 0x38,0x44,0x44,0x44,0x38, 0x7C,0x14,0x14,0x14,0x08,
    0x08,0x14,0x14,0x18,0x7C, 0x7C,0x08,0x04,0x04,0x08, 0x48,0x54,0x54,0x54,0x20,
    0x04,0x3F,0x44,0x40,0x20, 0x3C,0x40,0x40,0x20,0x7C, 0x1C,0x20,0x40,0x20,0x1C,
    0x3C,0x40,0x30,0x40,0x3C, 0x44,0x28,0x10,0x28,0x44, 0x0C,0x50,0x50,0x50,0x3C,
    0x44,0x64,0x54,0x4C,0x44, 0x00,0x08,0x36,0x41,0x00, 0x00,0x00,0x7F,0x00,0x00,
    0x00,0x41,0x36,0x08,0x00, 0x10,0x08,0x08,0x10,0x08, 0x78,0x46,0x41,0x46,0x78
])


class PonyColor:
    """TCS34725 색상 센서 제어 클래스"""

    def __init__(self, i2c, address=0x29):
        self.i2c = i2c
        self.address = address
        self.is_setup = False
        self.setup()

    def _write_byte(self, reg, value):
        self.i2c.writeto(self.address, bytes([0x80 | reg, value]))

    def _read_word(self, reg):
        self.i2c.writeto(self.address, bytes([0x80 | reg]))
        data = self.i2c.readfrom(self.address, 2)
        return data[1] << 8 | data[0]

    def _read_raw_data(self):
        self.setup()
        return [self._read_word(0x14 + offset * 2) for offset in range(4)]

    def setup(self):
        if self.is_setup:
            return
        self.is_setup = True
        self._write_byte(0x00, 0x03)
        self._write_byte(0x01, 0xD5)

    def set_integration_time(self, time_ms):
        time_val = max(0, min(255, int(255 - (time_ms / 2.4))))
        self._write_byte(0x01, time_val)

    def light(self):
        return self._read_raw_data()[0]

    def rgb(self):
        data = self._read_raw_data()
        c, r, g, b = data
        if c == 0:
            return [0, 0, 0]
        return [int(r*255/c), int(g*255/c), int(b*255/c)]

    def is_color(self, target, threshold=40):
        r, g, b = self.rgb()
        c = self.light()
        if c < 100:
            return False
        total = r + g + b
        if total == 0:
            return False
        rr, gr, br = r/total, g/total, b/total
        t = threshold / 255
        if target == "red":
            return rr > gr+t and rr > br+t and rr > 0.4
        elif target == "green":
            return gr > rr+t and gr > br+t and gr > 0.4
        elif target == "blue":
            return br > rr+t and br > gr+t*0.8 and br > 0.35
        elif target == "yellow":
            return rr > br+t and gr > br+t and abs(rr-gr) < 0.1 and rr+gr > 0.6
        return False

    def is_in_range(self, min_r, max_r, min_g, max_g, min_b, max_b):
        r, g, b = self.rgb()
        return (min_r<=r<=max_r) and (min_g<=g<=max_g) and (min_b<=b<=max_b)
