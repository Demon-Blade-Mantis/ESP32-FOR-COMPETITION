import asyncio
import sys
import threading

from bleak import BleakClient, BleakScanner

DEVICE_NAME = "ESP32-S3-BLE"
RX_UUID = "6e400002-b5a3-f393-e0a9-e50e24dcca9e"
TX_UUID = "6e400003-b5a3-f393-e0a9-e50e24dcca9e"


def stdin_reader(loop, queue):
    for line in sys.stdin:
        loop.call_soon_threadsafe(queue.put_nowait, line.rstrip("\n"))
    loop.call_soon_threadsafe(queue.put_nowait, None)


def on_notify(sender, data):
    text = data.decode("utf-8", errors="replace").rstrip("\r\n")
    print(f"\n[ESP32] {text}")
    print("[PC] ", end="", flush=True)


async def session(queue):
    print("正在扫描 ESP32-S3-BLE ...")
    device = await BleakScanner.find_device_by_name(DEVICE_NAME, timeout=10.0)
    if device is None:
        print("没有扫到设备，稍后重试")
        return False

    loop = asyncio.get_running_loop()
    lost = asyncio.Event()

    def on_disconnect(client):
        loop.call_soon_threadsafe(lost.set)

    async with BleakClient(device, disconnected_callback=on_disconnect) as client:
        await client.start_notify(TX_UUID, on_notify)
        print(f"已连接 {device.address}，输入内容回车发送，输入 exit 退出")
        print("[PC] ", end="", flush=True)
        while not lost.is_set():
            get_task = asyncio.ensure_future(queue.get())
            lost_task = asyncio.ensure_future(lost.wait())
            done, pending = await asyncio.wait({get_task, lost_task}, return_when=asyncio.FIRST_COMPLETED)
            for task in pending:
                task.cancel()
            if lost.is_set():
                break
            line = get_task.result()
            if line is None:
                return True
            if line.strip().lower() in ("exit", "quit"):
                return True
            if not line:
                print("[PC] ", end="", flush=True)
                continue
            await client.write_gatt_char(RX_UUID, (line + "\r\n").encode("utf-8"), response=False)
    print("连接断开")
    return False


async def main():
    loop = asyncio.get_running_loop()
    queue = asyncio.Queue()
    threading.Thread(target=stdin_reader, args=(loop, queue), daemon=True).start()
    while True:
        try:
            if await session(queue):
                break
        except Exception as exc:
            print("出错:", exc)
        print("1 秒后自动重连 ...")
        await asyncio.sleep(1)
    print("已退出")


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        pass
