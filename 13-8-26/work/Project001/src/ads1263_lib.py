
import time
import spidev
import RPi.GPIO as GPIO

# ADS1263 Constants
ADS1263_GAIN = {
    1: 0, 2: 1, 4: 2, 8: 3, 16: 4, 32: 5, 64: 6
}

ADS1263_DRATE = {
    38400: 0xF, 19200: 0xE, 14400: 0xD, 7200: 0xC,
    4800: 0xB, 2400: 0xA, 1200: 0x9, 400: 0x8,
    100: 0x7, 60: 0x6, 50: 0x5, 20: 0x4,
    10: 0x2, 5: 0x1
}

ADS1263_REG = {
    'ID': 0, 'POWER': 1, 'INTERFACE': 2, 'MODE0': 3, 'MODE1': 4, 'MODE2': 5,
    'INPMUX': 6, 'REFMUX': 15
}

ADS1263_CMD = {
    'RESET': 0x06, 'START1': 0x08, 'STOP1': 0x0A,
    'RDATA1': 0x12, 'WREG': 0x40, 'RREG': 0x20
}

class ADS1263:
    def __init__(self, cs_pin=22, drdy_pin=17, rst_pin=18):
        self.cs_pin = cs_pin
        self.drdy_pin = drdy_pin
        self.rst_pin = rst_pin
        
        self.spi = spidev.SpiDev()
        try:
            self.spi.open(0, 0)
        except FileNotFoundError:
            try:
                self.spi.open(0, 1)
            except FileNotFoundError:
                raise RuntimeError("No SPI device found. Please enable SPI in raspi-config.")
                
        self.spi.max_speed_hz = 2000000
        self.spi.mode = 0b01
        
        GPIO.setmode(GPIO.BCM)
        GPIO.setwarnings(False)
        GPIO.setup(self.rst_pin, GPIO.OUT)
        GPIO.setup(self.cs_pin, GPIO.OUT)
        GPIO.setup(self.drdy_pin, GPIO.IN, pull_up_down=GPIO.PUD_UP)

    def reset(self):
        GPIO.output(self.rst_pin, GPIO.HIGH)
        time.sleep(0.1)
        GPIO.output(self.rst_pin, GPIO.LOW)
        time.sleep(0.1)
        GPIO.output(self.rst_pin, GPIO.HIGH)
        time.sleep(0.1)

    def write_reg(self, reg, data):
        GPIO.output(self.cs_pin, GPIO.LOW)
        self.spi.writebytes([ADS1263_CMD['WREG'] | reg, 0x00, data])
        GPIO.output(self.cs_pin, GPIO.HIGH)

    def read_reg(self, reg):
        GPIO.output(self.cs_pin, GPIO.LOW)
        self.spi.writebytes([ADS1263_CMD['RREG'] | reg, 0x00])
        res = self.spi.readbytes(1)
        GPIO.output(self.cs_pin, GPIO.HIGH)
        return res[0]

    def write_cmd(self, cmd):
        GPIO.output(self.cs_pin, GPIO.LOW)
        self.spi.writebytes([cmd])
        GPIO.output(self.cs_pin, GPIO.HIGH)

    def init_adc1(self, gain=1, rate=1200):
        self.reset()
        # Check ID
        chip_id = self.read_reg(ADS1263_REG['ID']) >> 5
        if chip_id != 0x01:
            print(f"ADS1263: ID check failed (got {chip_id}, expected 1)")
            return False
            
        self.write_cmd(ADS1263_CMD['STOP1'])
        
        # INTERFACE: Disable Status and CRC (0x00)
        # 🎯 FIX: Explicitly disabling status byte to ensure RDATA returns 4 bytes of data immediately.
        self.write_reg(ADS1263_REG['INTERFACE'], 0x00)
        
        # POWER: Enable internal reference (bit 0 = 1)
        self.write_reg(ADS1263_REG['POWER'], 0x11)
        time.sleep(0.01) # Wait for ref to settle
        
        # MODE2: PGA enabled (0x00)
        gain_val = ADS1263_GAIN.get(gain, 0)
        rate_val = ADS1263_DRATE.get(rate, 0x9)
        mode2 = (gain_val << 4) | rate_val
        self.write_reg(ADS1263_REG['MODE2'], mode2)
        
        # REFMUX: AVDD/AVSS as REF (0x24)
        # 🎯 FIX: Load cells require ratiometric measurement. Since the load cell is powered by AVDD (5V), 
        # the ADC reference must also be AVDD. 
        self.write_reg(ADS1263_REG['REFMUX'], 0x24)
        
        # MODE1: Digital Filter (Sinc4 = 0x60)
        # 🎯 FIX: Sinc4 filter is required for 1200Hz. FIR is capped at 400Hz.
        self.write_reg(ADS1263_REG['MODE1'], 0x60)
        
        # Set Differential Channel AIN0-AIN1
        # INPMUX: AINP=0, AINN=1 -> 0x01
        self.write_reg(ADS1263_REG['INPMUX'], 0x01)
        
        self.write_cmd(ADS1263_CMD['START1'])
        print(f"ADS1263: Initialized (Gain={gain}, Rate={rate}SPS)")
        return True

    def wait_drdy(self, timeout_s=1.0):
        start = time.time()
        while GPIO.input(self.drdy_pin) == GPIO.HIGH:
            if time.time() - start > timeout_s:
                return False
        return True

    def read_adc1(self):
        """Read 32-bit signed integer from ADC1."""
        if not self.wait_drdy():
            return None
            
        GPIO.output(self.cs_pin, GPIO.LOW)
        # 🎯 FIX: Use xfer2 to perform command and read in a single contiguous SPI transaction.
        # This prevents the bit-shifts and corruption seen in high-frequency loops.
        # We send 0x12 (RDATA1) then 4 bytes of 0x00 to clock out the 32-bit result.
        resp = self.spi.xfer2([ADS1263_CMD['RDATA1'], 0x00, 0x00, 0x00, 0x00])
        GPIO.output(self.cs_pin, GPIO.HIGH)
        
        # Bytes 1, 2, 3, 4 are the data (Byte 0 is the response during the command byte)
        buf = resp[1:5]
        
        raw = (buf[0] << 24) | (buf[1] << 16) | (buf[2] << 8) | buf[3]
        
        # Handle 32-bit signed
        if raw & (1 << 31):
            raw -= (1 << 32)
            
        return raw

    def cleanup(self):
        self.write_cmd(ADS1263_CMD['STOP1'])
        self.spi.close()
