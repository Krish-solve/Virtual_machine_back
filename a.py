from fastapi import FastAPI
import uvicorn
import threading
import time, struct
from pydantic import BaseModel
from fastapi.middleware.cors import CORSMiddleware
import serial
import os
import ctypes
from ctypes import *
from pymodbus.datastore import ModbusSlaveContext, ModbusServerContext, ModbusSequentialDataBlock
from pymodbus.device import ModbusDeviceIdentification
from pymodbus.transaction import ModbusRtuFramer
from pymodbus.server.sync import ModbusSerialServer
import serial.tools.list_ports

# ------------------------------
# Config / global
# ------------------------------
MODE = "MODBUS"
server = None
stop_event = threading.Event()
dll_loaded = False
lib = None
current_settings = {
    "comPort": "COM15",
    "slaveid": 1,
    "baudRate": 9600,
    "stopBits": 1,
    "parity": "N"
}
dll_path = r"E:\krish-backup\VM_Tool\Sample_back_vm\w1_continuous.dll"
if not os.path.exists(dll_path):
    dll_path = r"E:\krish-backup\VM_Tool\Sample_back_vm\w1.dll"

app = FastAPI()
app.add_middleware(
    CORSMiddleware,
    allow_origins=["*"],
    allow_credentials=True,
    allow_methods=["*"],
    allow_headers=["*"],
)

@app.get("/")
def home():
    return {"message": "Hello Render!"}
frontend_data = {
    "ai": [0.0] * 8,
    "di": [0] * 8,
    "ai_value": [0] * 8,
    "ao_value": [0] * 4
}

# ------------------------------
# Modbus store
# ------------------------------
store = ModbusSlaveContext(
    co=ModbusSequentialDataBlock(0, [0] * 200),
    di=ModbusSequentialDataBlock(0, [0] * 200),
    hr=ModbusSequentialDataBlock(0, [0] * 512),
    ir=ModbusSequentialDataBlock(0, [0] * 200),
)
context = ModbusServerContext(slaves=store, single=True)

identity = ModbusDeviceIdentification()
identity.VendorName = "Krish Virtual Device"
identity.ProductName = "Modbus RTU Virtual Slave"
identity.MajorMinorRevision = "1.0"

# ------------------------------
# Helpers
# ------------------------------
def to_regs(x):
    b = struct.pack(">f", float(x))
    return struct.unpack(">HH", b)

def regs_to_float(h, l):
    raw = (h << 16) | l
    return struct.unpack('>f', raw.to_bytes(4, 'big'))[0]

# ------------------------------
# REST endpoints
# ------------------------------
class UpdateModel(BaseModel):
    ai: list[float]
    di: list[int]
    ai_value: list[int]
    ao_value: list[int]
class SettingModel(BaseModel):
    comPort: str
    slaveid: int
    baudRate: int
    stopBits: int
    parity: str
print("💾 NEW SETTINGS APPLIED:", current_settings)


@app.post('/setting')
async def update_settings(data: SettingModel):
    global current_settings

    # Parity mapping
    parity_map = {
        "N": "N", "NONE": "N",
        "E": "E", "EVEN": "E",
        "O": "O", "ODD": "O",
    }

    # ✔️ Update settings from frontend
    current_settings = {
        "comPort": data.comPort,
        "slaveid": data.slaveid,
        "baudRate": data.baudRate,
        "stopBits": data.stopBits,
        "parity": parity_map.get(data.parity.upper(), "N")
    }

    print("💾 NEW SETTINGS APPLIED:", current_settings)

    # ✔️ Restart MODBUS with new settings
    stop_modbus()
    time.sleep(0.3)  # small delay to allow port release
    start_modbus()

    return {
        "msg": "settings applied",
        "settings": current_settings
    }



@app.post("/update/ai")
async def update_values(data: UpdateModel):
    frontend_data["ai"] = data.ai
    frontend_data["di"] = data.di
    frontend_data["ai_value"] = data.ai_value
    frontend_data["ao_value"] = data.ao_value
    return {"msg": "updated"}

@app.get("/update/ao")
async def update_ao():
    ao_modes = context[0].getValues(3, 24, count=4)
    ao_raw = context[0].getValues(3, 28, count=8)
    do_raw = context[0].getValues(1, 0, count=6)

    ao_values = [
        regs_to_float(ao_raw[0], ao_raw[1]),
        regs_to_float(ao_raw[2], ao_raw[3]),
        regs_to_float(ao_raw[4], ao_raw[5]),
        regs_to_float(ao_raw[6], ao_raw[7])
    ]
    return {"modes": ao_modes, "values": ao_values, "do": do_raw}
@app.get("/comports")
def list_com_ports():
    ports = serial.tools.list_ports.comports()
    return [
        {
            "device": p.device,
            "name": p.name,
            "description": p.description,
            "hwid": p.hwid
        }
        for p in ports
    ]

def start_fastapi():
    uvicorn.run(app, host="0.0.0.0", port=8000)

threading.Thread(target=start_fastapi, daemon=True).start()

# ------------------------------
# Load DLL
# ------------------------------
def load_c_dll():
    global dll_loaded, lib
    if dll_loaded:
        return

    if not os.path.exists(dll_path):
        raise FileNotFoundError("DLL not found")

    print(">>> Loading DLL:", dll_path)
    lib = ctypes.CDLL(dll_path)

    # Frame functions
    lib.validate_frame.argtypes = [POINTER(c_uint8), c_int]
    lib.validate_frame.restype = c_int

    lib.feed_byte.argtypes = [c_uint8]
    lib.feed_byte.restype = None

    lib.sim_reset.argtypes = []
    lib.sim_reset.restype = None

    lib.get_last_response.argtypes = []
    lib.get_last_response.restype = c_uint8

    # VM run
    if hasattr(lib, "process_validated_frame_and_run_and_start"):
        lib.process_validated_frame_and_run_and_start.argtypes = []
        lib.process_validated_frame_and_run_and_start.restype = c_int
    else:
        lib.process_validated_frame_and_run.argtypes = []
        lib.process_validated_frame_and_run.restype = c_int

    # getters
    lib.get_all_ai.argtypes = [POINTER(c_float), c_int]
    lib.get_all_ai.restype = c_int
    lib.get_all_ao.argtypes = [POINTER(c_float), c_int]
    lib.get_all_ao.restype = c_int
    lib.get_all_coils.argtypes = [POINTER(c_uint8), c_int]
    lib.get_all_coils.restype = c_int

    # setters
    lib.set_ai.argtypes = [c_int, c_float]
    lib.set_ai.restype = None
    lib.set_di.argtypes = [c_int, c_uint8]
    lib.set_di.restype = None
    lib.set_coil.argtypes = [c_int, c_uint8]
    lib.set_coil.restype = None

    # VM continuous logic
    if hasattr(lib, "vm_run_cycle"):
        lib.vm_run_cycle.argtypes = []
        lib.vm_run_cycle.restype = c_int

    dll_loaded = True
    print(">>> DLL Loaded OK")

# ------------------------------
# Sync Functions
# ------------------------------
def sync_ai_to_c():
    if not dll_loaded:
        return
    buf = context[0].getValues(3, 8, count=16)
    # print("Syncing AI to C:", buf)
    for i in range(8):
        hi = buf[i*2]
        lo = buf[i*2+1]
        f = regs_to_float(hi, lo)
        lib.set_ai(i, c_float(f))
        # print(f"  AI[{i}] = {f}")

def sync_di_to_c():
    if not dll_loaded:
        return
    coils = context[0].getValues(1, 0, count=32)
    # print("Syncing DI to C:", coils)
    for i in range(32):
        val = int(coils[i])
        lib.set_di(i, c_uint8(val))
        lib.set_coil(i, c_uint8(val))
        # print(f"  DI[{i}] = {val}")

# ------------------------------
# Read outputs from C
# ------------------------------
def read_outputs_from_c():
    load_c_dll()
    ao_buf = (c_float * 4)()
    do_buf = (c_uint8 * 32)()
    while True:
        try:
            lib.get_all_ao(ao_buf, 4)
            for i in range(4):
                val = float(ao_buf[i])
                hi, lo = struct.unpack(">HH", struct.pack(">f", val))
                context[0].setValues(3, 28 + i*2, [hi, lo])
                print(f"  AO[{i}] = {val}")

            lib.get_all_coils(do_buf, 8)
            for i in range(8):
                context[0].setValues(1, i, [int(do_buf[i])])
                print(f"  DO[{i}] = {int(do_buf[i])}")
        except:
            pass
        time.sleep(1)

threading.Thread(target=read_outputs_from_c, daemon=True).start()

# ------------------------------
# VM logic loop — FIX FOR TIMERS!
# ------------------------------
def vm_logic_loop():
    load_c_dll()
    while True:
        try:
            if hasattr(lib, "vm_run_cycle"):
                lib.vm_run_cycle()  # run VM continuously
        except:
            pass
        time.sleep(0.2)  # 20Hz PLC scan rate

threading.Thread(target=vm_logic_loop, daemon=True).start()

# ------------------------------
# Update Modbus regularly
# ------------------------------
def update_modbus_registers():
    load_c_dll()
    while not stop_event.is_set():
        offset = 8
        for v in frontend_data["ai"]:
            high, low = to_regs(v)
            store.setValues(3, offset, [high, low])
            offset += 2

        store.setValues(1, 7, frontend_data["di"])
        store.setValues(3, 0, frontend_data["ai_value"])
        store.setValues(3, 24, frontend_data["ao_value"])

        # DO NOT SYNC AI HERE
        # Only DI should update continuously
        sync_di_to_c()

        time.sleep(0.1)


threading.Thread(target=update_modbus_registers, daemon=True).start()

# ------------------------------
# Serial Mode
# ------------------------------
def start_serial_mode():
    global MODE, current_settings
    load_c_dll()

    MODE = "SERIAL"
    print(">>> SERIAL MODE START")

    # Read values from updated settings
    ser_port = current_settings["comPort"]
    baud = current_settings["baudRate"]
    stop_bits = current_settings["stopBits"]
    parity = current_settings["parity"]

    print(f">>> Using Serial Settings: PORT={ser_port}, BAUD={baud}, STOP={stop_bits}, PARITY={parity}")

    try:
        ser = serial.Serial(
            ser_port,
            baudrate=baud,
            timeout=1,
            stopbits=stop_bits,
            bytesize=8,
            parity=parity
        )
    except Exception as e:
        print("Serial err:", e)
        MODE = "MODBUS"
        return

    while True:
        data = ser.read(128)
        if not data:
            continue

        print("RX >>>", data)

        lib.sim_reset()
        for b in data:
            lib.feed_byte(c_uint8(b))

        try:
            if hasattr(lib, "process_validated_frame_and_run_and_start"):
                rc = lib.process_validated_frame_and_run_and_start()
            else:
                rc = lib.process_validated_frame_and_run()
        except:
            rc = -1

        try:
            resp = lib.get_last_response()
            if resp != 0:
                ser.write(bytes([resp]))
        except:
            pass

        ser.close()
        context[0].setValues(3, 38, [0])
        MODE = "MODBUS"
        print(">>> SERIAL DONE, BACK TO MODBUS")
        return


# ------------------------------
# Watch HR38
# ------------------------------
def watch_register_38():
    global MODE
    while True:
        try:
            HR38 = context[0].getValues(3, 38, count=1)[0]
            if MODE == "MODBUS" and HR38 == 1:
                print(">>> HR38=1 -> SERIAL MODE",HR38)
                stop_modbus()
                start_serial_mode()
                start_modbus()
        except:
            pass
        time.sleep(0.1)

threading.Thread(target=watch_register_38, daemon=True).start()

def start_modbus():
    global MODE, server, current_settings

    MODE = "MODBUS"
    print("🚀 Starting MODBUS with settings:", current_settings)

    server = ModbusSerialServer(
        context=context,
        framer=ModbusRtuFramer,
        identity=identity,
        port=current_settings["comPort"],
        baudrate=current_settings["baudRate"],
        stopbits=current_settings["stopBits"],
        bytesize=8,
        parity=current_settings["parity"],
        timeout=0.5,
        modbus_io_timeout=0.2
    )

    threading.Thread(target=server.serve_forever, daemon=True).start()


def stop_modbus():
    global server
    if server:
        try:
            server.server_close()
        except:
            pass
    server = None
last_hr38 = 0  # global state

def hr38_trigger_thread():
    global last_hr38
    load_c_dll()

    while True:
        try:
            hr38 = context[0].getValues(3, 38, count=1)[0]

            # rising edge: 0 -> 1
            if hr38 == 1 and last_hr38 == 0:
                print(">>> HR38 Trigger: Sending AI to C VM")

                sync_ai_to_c()   # send AI once

                # reset HR38 to 0
                context[0].setValues(3, 38, [0])

                print(">>> HR38 Reset -> 0")

            last_hr38 = hr38

        except Exception as e:
            print("HR38 Thread Error:", e)

        time.sleep(0.1)

threading.Thread(target=hr38_trigger_thread, daemon=True).start()

# ------------------------------
# Start
# ------------------------------
print("System Ready. Starting MODBUS...")
start_modbus()
