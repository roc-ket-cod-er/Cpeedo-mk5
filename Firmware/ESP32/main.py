# Important Imports
from machine import Pin, UART, freq

# Prevent Automatic Shutdown / Comms
stm_com = Pin(43, Pin.OUT)
stm_com.off()

# Imports
from gps import GPS
from time import sleep_ms, ticks_ms, ticks_diff
import uasyncio as asyncio

from wifi import Wifi
from sim7080g import Cell
from mqtt import MQTT
from spi_comms import Comms
import secrets
import os

# Check if boot was for tracking or for 
track_pin = Pin(44, Pin.IN)
TRACK = True if track_pin.value() else False

# If running normally, import other things and initialize screen
if not TRACK:
    from screen import TFT
    from ui import UI
    import gc
    
    tft = TFT()

# Simple swap-ins to help simplify typing
ms = "ms"

# initialize objects
cell = Cell()
gps = GPS()
wifi = Wifi()
mqtt = MQTT(cell, wifi)
comms = Comms()

cell_free = True
battery = -1

# initialize IOs
shut_off_pin = Pin(0, Pin.IN, Pin.PULL_UP)
shut_off_pin2= Pin(44,Pin.IN, Pin.PULL_DOWN)

# Some variables
time_since_last_rotation = ticks_ms()


# -------------- Function Defines ---------------- #

# To shut everything down
def shut_down(asap):
    if cell.is_off and asap==False:
        sleep_ms(500)
    else:
        cell.off()
        
    if cell.is_off:
        stm_com.on()
    else:
        shut_down(asap)
    
def wheel_irq(pin):
    global rotations, time_since_last_rotation
    if ticks_diff(ticks_ms(), time_since_last_rotation) > 120:
        rotations += 1
        time_since_last_rotation = ticks_ms()
    
    
async def update_mqtt():
    global cell_free, battery
    if not cell_free:
        await asyncio.sleep_ms(10000)
        if not cell_free:
            return False
    cell_free = False
    try:
        # Connect to mqtt
        await cell.aon()
    
        btry = await cell.abtry()
    
        for i in range(5):
            if btry == [-1,-1]:
                await asyncio.sleep_ms(5)
                btry = await cell.abtry()
            else:
                break
    
        battery = btry[0]    # the screen loop draws it
    
        if gps.lock:
            await mqtt.amsg(f'{gps.pos[1][0]} {gps.pos[1][1]} {gps.pos[0][0]} {gps.pos[0][1]} {gps.spd}', "trips", qos=0, debug=True)
    
        await cell.aoff()
    except OSError as e:
        print(e)
    finally:
        cell_free = True

def read_battery():
    # battery mV from the STM32: header, value, inverted value
    for _ in range(100):
        r = comms.read_bytes()
        if r[0] == 0xB5 and r[1] ^ r[3] == 0xFF and r[2] ^ r[4] == 0xFF:
            return (r[1] << 8) | r[2]
        sleep_ms(7)
    return -1

async def try_home(info):
    ssid = getattr(secrets, "home_ssid", None)
    if not ssid:
        return False
    for _ in range(2):
        wifi.on()
        try:
            if await wifi._connect(ssid, secrets.wifi_info[ssid], timeout=10):
                if wifi.connect_to_mqtt() is True:
                    try:
                        with open("fail.txt") as f:
                            prev = " prev_fail=" + f.read()
                    except OSError:
                        prev = ""
                    wifi.msg(f"home {info}{prev}", "other-info", qos=1)
                    wifi.client.disconnect()
                    if prev:
                        os.remove("fail.txt")
                    return True
        except Exception as e:
            print(e)
        wifi.off()
    return False

def send_cell(msg, feed):
    err = "publish failed"
    for _ in range(2):
        try:
            if cell.send_message(msg, feed):
                return True
        except OSError as e:
            err = str(e)
    with open("fail.txt", "w") as f:
        f.write(f"{feed}: {err}")
    return False

async def track_away(st, info):
    cell.on()    # registers while GPS looks for a fix

    while ticks_diff(ticks_ms(), st) < 25_000:
        gps.update(4096)
        if gps.sats[0] > 5:
            break
        sleep_ms(20)

    while ticks_diff(ticks_ms(), st) < 40_000:
        sleep_ms(20)
        gps.update(4096)
        if gps.lock:
            break

    gps.ban_updates()
    waited = ticks_diff(ticks_ms(), st) // 1000
    stats = f'{"/".join(map(str, gps.sats))}s {gps.gps.hdop} hdop {info} waited: {waited}s'

    if gps.lock:
        gps.off()
        # stop at the first failure so retries fit in the STM32 timeout
        (send_cell(f"{gps.pos[1][0]}", "latitude")
            and send_cell(f"{gps.pos[0][0]}", "longitude")
            and send_cell(f"{round(gps.speed, 2)}km/h {stats}", "other-info"))
    else:
        send_cell(f"NO LOCK: {stats}", "other-info")

# ---------------- TRACKING CODE STARTS HERE ----------------- #
async def track():
    try:
        freq(80_000_000)
        st = ticks_ms()
        modem_was_on = cell.is_on    # should always be False
        info = f"{read_battery()}mV modem_was_on={modem_was_on}"
        if await try_home(info):
            gps.off()
        else:
            await track_away(st, info)
    except KeyboardInterrupt:
        return
    except Exception as e:
        print(e)
    shut_down(True)
    
# -------------------- MAIN LOOP STARTS HERE -------------------- #
async def gps_task():
    while True:
        gps.update(1024)
        await asyncio.sleep_ms(10)

async def network_task():
    await asyncio.sleep_ms(3000)    # let the screens come up first
    while True:
        if cell_free:
            asyncio.create_task(update_mqtt())
        await asyncio.sleep_ms(45_000)

async def main():
    global rotations
    # Track if requested
    if TRACK:
        await track()
        return 1
    # Max out speed
    freq(240_000_000)
    
    rotations = 0
    wheel_pin = Pin(3, Pin.IN, Pin.PULL_UP)
    wheel_pin.irq(trigger=Pin.IRQ_RISING, handler=wheel_irq)
    
    ui = UI(tft, comms)
    ui.draw_static()
    
    # Clear GPS Buffer
    gps.uart.read()
    
    asyncio.create_task(gps_task())
    asyncio.create_task(network_task())
    
    last_gc_collect = ticks_ms()
    last_draw = ticks_ms() - 100
    
    while True:
        # Touch is checked every pass so buttons react immediately
        off_held = ui.poll_touch()
        
        if off_held or not shut_off_pin.value() or shut_off_pin2.value():
            tft.off()
            shut_down(True)
        
        if ticks_diff(ticks_ms(), last_draw) >= 100:
            last_draw = ticks_ms()
            # read the parser directly so drawing never waits on the GPS port
            ui.show_speed(gps.gps.speed[2])
            ui.show_status(gps, battery)
            ui.show_ride(rotations)
        
        if ticks_diff(ticks_ms(), last_gc_collect) > 60_000:
            gc.collect()
            last_gc_collect = ticks_ms()
        
        await asyncio.sleep_ms(15)

if __name__ == '__main__':
    try:
        asyncio.run(main())
    finally:
        cell.off()
