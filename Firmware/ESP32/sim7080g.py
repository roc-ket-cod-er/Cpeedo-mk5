from machine import UART, Pin
from time import sleep_ms, ticks_ms, ticks_diff, ticks_add
import secrets
import uasyncio as asyncio

class Cell(object):
    def __init__(self, pwrkey=48, pwr_detect=15, init_uart=True, baudrate=921600):
        self.pwrkey = Pin(pwrkey, Pin.OUT)
        self.pwrkey.value(0)
        self.pwr_detect = Pin(pwr_detect, Pin.IN)
        self.baudrate = baudrate
        self.init_uart(1, baudrate=baudrate)
        self.comms_availible = True
        if self.is_on:
            self.sync_baud(baudrate)
            
    def sync_baud(self, target_baud=921600):
        for baud in (target_baud, 115200):
            self.init_uart(1, baudrate=baud)
            resp = self.at("AT", wait=0.2, include="")
            if resp and "OK" in str(resp):
                if baud != target_baud:
                    self.at(f"AT+IPR={target_baud}", wait=0.5, include="")
                    sleep_ms(100)
                    self.init_uart(1, baudrate=target_baud)
                return True
        return False
                
    def warn(self, msg):
        print("ERROR:", msg)
        
    def init_uart(self, uart, baudrate=115200, tx=41, rx=42, cts=40, rts=39):
        self.uart = UART(uart, baudrate=baudrate, tx=tx, rx=rx, cts=cts, rts=rts, rxbuf=32768)
    
    def cmd(self, cmd):
        self.uart.write(cmd+"\r\n")
    
    def at(self, cmd, wait=10, include="AT+", show=False, end="\n", exWait=0, search=False):
        if cmd[0:2] == "AT":
            include=''
        resp = b''
        found = False
        start = ticks_ms()
        self.uart.read()    
        self.cmd(include+cmd)
        
        while ticks_ms() - start < wait * 1000:
            if self.uart.any():
                resp += self.uart.read()
                if not search:
                    if b'OK' in resp or b'ERROR' in resp:
                        found = True
                        break
                else:
                    if search in resp:
                        found = True
                        break
            sleep_ms(1)
        sleep_ms(int(exWait*1000))
        if self.uart.any():
            resp += self.uart.read()
        if show:
            print(">>", cmd)
        if resp:
            try:
                if show:
                    print("<<", resp.decode(), end=end)
                return resp.decode()
            except UnicodeError:
                if show:
                    print("<< UNICODE ERROR", end="\t")
                    print("resp", end=end)
                return resp
        else:
            if show:
                print()
            return None
        
    async def aat(self, cmd, wait=10, include="AT+", show=False, end="\n", exWait=0, search=False):
        if cmd[0:2] == "AT":
            include=''
        if show:
            print("waiting")
        while not self.comms_availible:
            await asyncio.sleep_ms(5)
        self.comms_availible = False
        resp = b''
        found = False
        start = ticks_ms()
        self.uart.read()    
        self.cmd(include+cmd)
        while ticks_ms() - start < wait * 1000:
            if self.uart.any():
                resp += self.uart.read()
                if b'OK' in resp or b'ERROR' in resp:
                    found = True
                    break
                elif search:
                    if search in resp:
                        found = True
                        break
            await asyncio.sleep_ms(5)
        await asyncio.sleep_ms(int(exWait*1000))
        if self.uart.any():
            resp += self.uart.read()
        if show:
            print(">>", cmd)
        if resp:
            try:
                if show:
                    print("<<", resp.decode(), end=end)
                self.comms_availible = True
                return resp.decode()
            except UnicodeError:
                if show:
                    print("<< UNICODE ERROR", end="\t")
                    print("resp", end=end)
                self.comms_availible = True
                return resp
        else:
            if show:
                print()
            self.comms_availible = True
            return None

    @property
    def is_on(self):
        if self.pwr_detect.value():
            return True
        return False
    
    @property
    def is_off(self):
        return not self.is_on
    
    
    def turn_on(self, shush=False, wait_for_boot=True):
        if self.is_on:
            if not shush:
                self.warn("already on")
            self.sync_baud(self.baudrate)
            return
        self.pwrkey.value(1)
        sleep_ms(1300)
        self.pwrkey.value(0)

        if wait_for_boot:
            for _ in range(40):
                if self.sync_baud(self.baudrate):
                    break
                sleep_ms(100)
            
    def pwr_on(self, shush=False, wait_for_boot=True):
        return self.turn_on(shush, wait_for_boot)     
    def power_on(self, shush=False, wait_for_boot=True):
        return self.turn_on(shush, wait_for_boot)      
    def boot(self, shush=False, wait_for_boot=True):
        return self.turn_on(shush, wait_for_boot)
    def on(self, shush=False, wait_for_boot=True):
        return self.turn_on(shush, wait_for_boot)
    
    async def aon(self, shush=False, wait_for_boot=True):
        if self.is_on:
            if not shush:
                print("ERROR: already on")
            self.sync_baud(self.baudrate)
            return
        self.pwrkey.value(1)
        await asyncio.sleep_ms(1500)
        self.pwrkey.value(0)

        if wait_for_boot:
            for _ in range(40):
                if self.sync_baud(self.baudrate):
                    break
                await asyncio.sleep_ms(100)

    async def aoff(self, shush=False, hold=False):
        if self.is_off:
            if not shush:
                self.warn("already off")
            return
        self.pwrkey.value(1)
        await asyncio.sleep_ms(1500)
        self.pwrkey.value(0)
        # wait for it to really power down, so nobody pulses PWRKEY again
        start = ticks_ms()
        while self.is_on and ticks_diff(ticks_ms(), start) < 5000:
            await asyncio.sleep_ms(100)
    
    def off(self, shush=False, hold=True):
        if self.is_off:
            if not shush:
                self.warn("already off")
            return
        if hold:
            sleep_ms(100)
        self.pwrkey.value(1)
        sleep_ms(1300)
        self.pwrkey.value(0)
        if hold:
            start = ticks_ms()
            while self.is_on and ticks_diff(ticks_ms(), start) < 5000:
                sleep_ms(100)
            
    def turn_off(self, shush=False, hold=True):
        self.off(shush=False, hold=True)
    def power_off(self, shush=False, hold=True):
        self.off(shush=False, hold=True)
    def shut_down(self, shush=False, hold=True):
        self.off(shush=False, hold=True)
    
    
    def connected(self):
        resp = self.at("SMSTATE?") or ""
        if '+SMSTATE: 1' in resp:
            return "mqtt"
        resp = self.at("SHSTATE?") or ""
        if '+SHSTATE: 1' in resp:
            print(resp)
            return "web"
        return None
    
    @property
    def is_connected(self):
        return self.connected()

    def _check(self, deadline):
        if ticks_diff(deadline, ticks_ms()) < 0:
            raise OSError("no cell service")
    
    def connect(self, server, url='', force=False, deb=True):
        if url.endswith("/"):
            url = url[:-1]
        
        if not self.is_on:
            self.power_on()
            
        deadline = ticks_add(ticks_ms(), 30_000)
        while "99,99" in (self.at("CSQ") or "99,99"):		# signal
            self._check(deadline)
            sleep_ms(50)
            
        mqtt = ['io', 'adafruit', 'mqtt']
        web  = ['https', "web", "http"]
        
        if not force:
            if server in mqtt:
                if self.connected() == "mqtt":
                    return
            elif server in web:
                if self.connected() == "web":
                    return
            else:
                self.warn("huh?")
        
        self.at('SMDISC', show=deb) #DISCONNECT FROM ADAFRUIT IO
        self.at('SHDISC', show=deb)  #DISCONNECT FROM HTTP
        self.at('CGDCONT=1,"IP","simbase"', show=deb)

        self.at("CEREG?", show=deb)		#signal type

        while "NO SERVICE" in (self.at("CPSI?", show=deb) or "NO SERVICE"):
            self._check(deadline)
            self.at("CSQ", show=deb)
            self.at("CEREG?", show=deb) 
            sleep_ms(100)

        #self.at("AT+CGACT?")		#active?
        #self.at('AT+CGDCONT?')		#ip & stuff
        self.at('CGPADDR=1')		#connect to wifi
        
        self.at('CNACT?', show=deb)
        self.at('CNACT=0,1', exWait=0.1, show=deb)
        self.at('CACID=0', show=deb)

        if server in mqtt:
            self.at('SMCONF="URL","io.adafruit.com",1883')
            self.at(f'SMCONF="CLIENTID","{secrets.client_id}"')
            self.at(f'SMCONF="USERNAME","{secrets.user_name}"')
            self.at(f'SMCONF="PASSWORD","{secrets.key}"')
            self.at('SMCONN', 10)
        if server in web:
            self.at('SHCONF="BODYLEN",1024', show=deb)
            self.at('SHCONF="HEADERLEN",350', show=deb)
            self.at(f'SHCONF="URL","{url}"', show=deb)
            self.at('SHCONN', show=deb)
            
    async def aconnect(self, server, url='', force=False, show=True):
        if url.endswith("/"):
            url = url[:-1]
        while not self.comms_availible:
            await asyncio.sleep_ms(5)
        if not self.is_on:
            await self.aon()
            
        deadline = ticks_add(ticks_ms(), 30_000)
        while "99,99" in (await self.aat("CSQ") or "99,99"):		# signal
            self._check(deadline)
            await asyncio.sleep_ms(100)
            
        mqtt = ['io', 'adafruit', 'mqtt']
        web  = ['https', "web", "http"]
        
        if not force:
            if server in mqtt:
                if self.connected() == "mqtt":
                    return
            elif server in web:
                if self.connected() == "web":
                    return
            else:
                self.warn("huh?")
        
        await self.aat('SMDISC') #DISCONNECT FROM ADAFRUIT IO
        await self.aat('SHDISC')  #DISCONNECT FROM HTTP
        await self.aat('CGDCONT=1,"IP","simbase"')

        if show:
            await self.aat("CEREG?", show=True)		#signal type

        while "NO SERVICE" in (self.at("CPSI?") or "NO SERVICE"):
            self._check(deadline)
            '''self.at("CSQ")
            self.at("CEREG?")'''
            await asyncio.sleep_ms(100)

        #self.at("AT+CGACT?")		#active?
        #self.at('AT+CGDCONT?')		#ip & stuff
        await self.aat('CGPADDR=1')		#connect to wifi
        
        await self.aat('CNACT=0,1', exWait=0.1)
        await self.aat('CACID=0')

        if server in mqtt:
            await self.aat('SMCONF="URL","io.adafruit.com",1883')
            await self.aat(f'SMCONF="CLIENTID","{secrets.client_id}"')
            await self.aat(f'SMCONF="USERNAME","{secrets.user_name}"')
            await self.aat(f'SMCONF="PASSWORD","{secrets.key}"')
            await self.aat('SMCONN', 15)
        if server in web:
            await self.aat('SHCONF="BODYLEN",1024')
            await self.aat('SHCONF="HEADERLEN",350')
            await self.aat(f'SHCONF="URL","{url}"')
            await self.aat('SHCONN')
        
        if show:
            print(self.is_connected, "connected, iirc")
            
    def send_message(self, msg, feed="test"):
        self.connect('io')
        self.at(f'SMPUB="space_coder/feeds/{feed}",{len(str(msg))},1,0', end=" ", search=">")
        self.uart.write(str(msg))
            
        start = ticks_ms()
        resp = b''
        found = False
        
        while ticks_ms() - start < 5000:
            sleep_ms(1)
            if self.uart.any():
                resp += self.uart.read()
                if b'OK' in resp or b'ERROR' in resp:
                    found = True
                    break
        try:
            print(resp.decode())
        except Exception as e:
            print(e)
            print(resp)
            
            
    async def amsg(self, msg, feed, debug=False):
        await self.aconnect('io', show=debug)
        while not self.comms_availible:
            await asyncio.sleep_ms(5)
        await self.aat(f'SMPUB="space_coder/feeds/{feed}",{len(str(msg))},1,0', end=" ", search=">")
        self.comms_availible = False
        self.uart.write(str(msg))
        start = ticks_ms()
        resp = b''
        found = False
        
        while ticks_ms() - start < 5000:
            await asyncio.sleep_ms(10)
            if self.uart.any():
                resp += self.uart.read()
                if b'OK' in resp or b'ERROR' in resp:
                    found = True
                    break
        if debug:
            try:
                print(resp.decode())
            except Exception as e:
                print(e)
                print(resp)
                
        self.comms_availible = True
    
    def sleep(self, duration, unit="s"):
        if unit == "s":
            sleep_ms(duration * 1000)
        else:
            sleep_ms(duration)
            
    @property
    def btry(self):
        try:
            btry, btryV = self.at('CBC', show=False).split(',')[1:3]
            
            btryV = int(btryV[0:4])
            btry = int(btry)
            
            return btry, btryV
        except (IndexError, ValueError, AttributeError):
            return [-1, -1]
        
    async def abtry(self):
        try:
            resp = await self.aat('CBC', show=False)
            btry, btryV = resp.split(',')[1:3]
            
            btryV = int(btryV[0:4])
            btry = int(btry)
            
            return btry, btryV
        except (IndexError, ValueError, AttributeError) as e:
            print(e)
            return [-1, -1]
        
    @property
    def version(self):
        return "v1.1.0"
    @property
    def _version(self):
        return [1, 1, 0]
    
    def ensure_data_up(self, apn="simbase"):
        while "99,99" in (self.at("CSQ") or "99,99"):
            sleep_ms(100)
        self.at(f'CGDCONT=1,"IP","{apn}"')
        while "NO SERVICE" in (self.at("CPSI?") or "NO SERVICE"):
            sleep_ms(200)
        if '+CNACT: 0,1' not in (self.at("CNACT?") or ""):
            self.at("CNACT=0,1", exWait=0.5)
            for _ in range(10):
                if '+CNACT: 0,1' in (self.at("CNACT?") or ""):
                    break
                sleep_ms(200)
        self.at("CACID=0")
    
    def set_high_speed_uart(self, target_baud=921600):
        # 1. Check if the modem is already at target_baud (e.g., after a soft reboot)
        self.init_uart(1, baudrate=target_baud)
        if self.at("AT", wait=0.3, include="") and "OK" in self.at("AT", wait=0.3, include=""):
            print(f"Already synced at {target_baud} baud")
            return True

        # 2. Otherwise connect at default 115200 and switch the modem to target_baud
        self.init_uart(1, baudrate=115200)
        if not self.at("AT", wait=1, include=""):
            print("Modem not responding at 115200")
            return False

        self.at(f"AT+IPR={target_baud}", wait=1, include="")
        sleep_ms(100)
        self.init_uart(1, baudrate=target_baud)
        
        # 3. Verify communication at the new speed
        resp = self.at("AT", wait=1, include="")
        print("Switched to 921600:", resp.strip() if resp else "FAILED")
        return bool(resp and "OK" in resp)
        
        
def recv_tcp_chunk(cell, cid=0, max_len=1400, timeout_ms=500):
    pending = cell.uart.read() or b""
    remote_closed = b"+CASTATE: 0,0" in pending

    cell.cmd(f"AT+CARECV={cid},{max_len}")
    buf = b""
    t0 = ticks_ms()
    while ticks_diff(ticks_ms(), t0) < timeout_ms:
        if cell.uart.any():
            buf += cell.uart.read()
            if b"+CASTATE: 0,0" in buf:
                remote_closed = True
            idx = buf.find(b"+CARECV:")
            if idx != -1:
                line_end = buf.find(b"\r\n", idx)
                if line_end != -1:
                    header = buf[idx + 8:line_end]
                    if b"," not in header:
                        if b"OK" in buf[line_end:]:
                            return 0, b"", remote_closed
                    else:
                        comma = buf.find(b",", idx)
                        n = int(buf[idx + 8:comma].strip())
                        if len(buf) >= comma + 1 + n + 6 and b"OK" in buf[comma + 1 + n:]:
                            return n, buf[comma + 1:comma + 1 + n], remote_closed
            elif b"ERROR" in buf:
                return -1, b"", True
        sleep_ms(1)
    return 0, b"", remote_closed


def exit_transparent_mode(cell):
    sleep_ms(1100)
    cell.uart.write(b"+++")
    sleep_ms(1100)
    cell.uart.read()  # Flush OK


if __name__ == '__main__':
    cell = Cell()
    cell.on()
    exit_transparent_mode(cell)

    print("baud is now 921600" if cell.set_high_speed_uart(921600) else "uhhhh baud failed !?")
    cell.ensure_data_up()
    
    cell.at('AT+SNPING4="8.8.8.8",30,32,1000', show=True, wait=60)
    exit
    
    if 1:
        cell.at('AT+CPSMS=0')
        cell.at('AT+CEDRXS=0')

        cell.at('AT+CAOPEN=0,0,"UDP","1.1.1.1",9', show=True, search="+CAOPEN:", wait=15)

        payload = b"X" * 1460
        packets = 30

        st = ticks_ms()
        for _ in range(packets):
            cell.at(f'AT+CASEND=0,{len(payload)}', search=">", exWait=0)
            cell.uart.write(payload)
            rx = b""
            t0 = ticks_ms()
            while ticks_diff(ticks_ms(), t0) < 1000:
                if cell.uart.any():
                    rx += cell.uart.read()
                    if b'OK' in rx or b'ERROR' in rx:
                        break
        end = ticks_ms()

        cell.at('AT+CACLOSE=0', show=True)

        elapsed = ticks_diff(end, st) / 1000
        kbps = (len(payload) * packets * 8) / elapsed / 1000
        print(f"921600-baud Uplink: {len(payload)*packets} bytes in {elapsed:.2f}s ({kbps:.2f} kbps)")

    if 0:
        cell.at('AT+CPSMS=0')
        cell.at('AT+CEDRXS=0')
        cell.at('AT+IFC=2,2')

        cell.at('AT+CACFG="RCVBUF",29200')
        cell.at('AT+CACFG="SNDBUF",29200')
        cell.at('AT+CACFG="SACK",1')
        cell.at('AT+CACFG="TCP_NODELAY",1')
        cell.at('AT+CACFG="TRANSPKTSIZE",1460')
        cell.at('AT+CACFG="TRANSWAITTM",2')


        cell.at('AT+CASWITCH=0,1', show=True)
        conn = cell.at('AT+CAOPEN=0,0,"TCP","archive.ubuntu.com",80', show=True, search=b"CONNECT", wait=15)

        if conn and "CONNECT" in str(conn):
            req = (
                b"GET /ubuntu/ls-lR.gz HTTP/1.1\r\n"
                b"Host: archive.ubuntu.com\r\n"
                b"Range: bytes=0-204799\r\n"
                b"Connection: close\r\n\r\n"
            )
            cell.uart.write(req)

            raw = b""
            headers_done = False
            content_length = None
            body_bytes = 0

            st = ticks_ms()
            last_rx = st

            while ticks_diff(ticks_ms(), st) < 30000:
                if cell.uart.any():
                    chunk = cell.uart.read()
                    last_rx = ticks_ms()
                    if not headers_done:
                        raw += chunk
                        if b"\r\n\r\n" in raw:
                            hdr, body = raw.split(b"\r\n\r\n", 1)
                            print("Server Header:", hdr.splitlines()[0].decode("ascii", "ignore"))
                            for line in hdr.decode("ascii", "ignore").splitlines():
                                if line.lower().startswith("content-length:"):
                                    content_length = int(line.split(":", 1)[1].strip())
                            body_bytes += len(body)
                            headers_done = True
                            raw = b""
                    else:
                        body_bytes += len(chunk)

                    if content_length is not None and body_bytes >= content_length:
                        break
                else:
                    if headers_done and body_bytes > 0 and ticks_diff(ticks_ms(), last_rx) > 2500:
                        break
                    sleep_ms(1)

            exit_transparent_mode(cell)
            cell.at('AT+CACLOSE=0', show=True)
            cell.at('AT+CASWITCH=0,0', show=True)

            elapsed = ticks_diff(last_rx, st) / 1000
            kbps = (body_bytes * 8) / elapsed / 1000 if elapsed > 0 else 0
            print(f"Transparent Downlink: {body_bytes}/{content_length} bytes in {elapsed:.2f}s ({kbps:.2f} kbps)")

if __name__ == '__main__':
    raise
    cell = Cell()
    cell.connect("web", "http://speedtest.milkywan.fr")
    st=ticks_ms()
    amount = int(cell.at('AT+SHREQ="/files/1M.iso",1', show=True, exWait=0.1, search="+SHREQ:", wait=1000).split(",")[-1])
    end=ticks_ms()
    
    print(amount)
    read_amount=0
    
    while read_amount < amount:
        print(cell.at(f'AT+SHREAD={read_amount},{min(2048, amount-read_amount)}', show=False, search="+SHREAD", exWait=0.1).split(str(min(2048, amount-read_amount)))[-1])
        read_amount += 2048
        
    cell.at("SHDISC")
    
    print(amount, end-st)
