"""Package and upload a WL1 STM32F411 application over a ZX-D30 or serial port."""

import argparse
import asyncio
import struct
import sys
import zlib
from contextlib import asynccontextmanager
from pathlib import Path


BOARD = 0x46314C57
VECTOR = 0x08008200
APP_LIMIT = 0x08060000 - VECTOR
TARGET_OFFSET = 0x200
CODE_OFFSET = TARGET_OFFSET + 8
PACKAGE_MAGIC = b"WL1OTA1\0"
COMMIT = 0x314B4F57
HEADER = struct.Struct("<8s6I")
FRAME_MAGIC = b"WOTA"
FRAME_FIELDS = struct.Struct("<BIH")
ACK_DATA = struct.Struct("<BI")
HELLO, BEGIN, DATA, FINISH, RUN = range(1, 6)
OP_NAMES = {HELLO: "HELLO", BEGIN: "BEGIN", DATA: "DATA", FINISH: "FINISH", RUN: "RUN"}
STATUS = {1: "bad request", 2: "bad header", 3: "no active session",
          4: "unexpected offset or conflicting data", 5: "bad image", 6: "flash error"}
BLOCK_SIZE = 256
FFE0 = "0000ffe0-0000-1000-8000-00805f9b34fb"
FFE1 = "0000ffe1-0000-1000-8000-00805f9b34fb"
FFE2 = "0000ffe2-0000-1000-8000-00805f9b34fb"


class OtaError(Exception):
    """A package, connection or bootloader protocol failure."""


def validate_image(image):
    if not CODE_OFFSET + 2 <= len(image) <= APP_LIMIT:
        raise OtaError("Application size is outside the WL1 application slot")
    if struct.unpack_from("<II", image, TARGET_OFFSET) != (BOARD, VECTOR):
        raise OtaError("Application target signature or link address is wrong")
    stack, reset = struct.unpack_from("<II", image)
    if not (0x20000000 < stack <= 0x20020000 and stack % 8 == 0):
        raise OtaError("Invalid initial stack pointer")
    if not (reset & 1 and VECTOR + CODE_OFFSET <= (reset & ~1) <= VECTOR + len(image) - 2):
        raise OtaError("Reset handler must point to Thumb code after the application vector table and target tag")


def make_package(image):
    validate_image(image)
    prefix = struct.pack("<8s4I", PACKAGE_MAGIC, BOARD, VECTOR, len(image), zlib.crc32(image))
    return prefix + struct.pack("<II", zlib.crc32(prefix), COMMIT) + image


def unpack(package):
    if len(package) < HEADER.size:
        raise OtaError("Truncated WL1 OTA header")
    magic, board, address, size, image_crc, header_crc, commit = HEADER.unpack_from(package)
    if (magic, board, address, commit) != (PACKAGE_MAGIC, BOARD, VECTOR, COMMIT):
        raise OtaError("Expected a WL1 OTA package for this board and application slot")
    if header_crc != zlib.crc32(package[:24]):
        raise OtaError("OTA header CRC mismatch")
    image = package[HEADER.size:]
    if size != len(image) or image_crc != zlib.crc32(image):
        raise OtaError("OTA application length or CRC mismatch")
    validate_image(image)
    return package[:HEADER.size], image


def encode_frame(op, arg, data=b""):
    body = FRAME_FIELDS.pack(op, arg, len(data)) + data
    return FRAME_MAGIC + body + struct.pack("<I", zlib.crc32(body))


class AckReader:
    """Extract fixed-size replies from a fragmented, possibly noisy UART stream."""

    def __init__(self):
        self.buffer = bytearray()

    async def read(self, transport, op, arg):
        start = len(FRAME_MAGIC)
        data_at = start + FRAME_FIELDS.size
        crc_at = data_at + ACK_DATA.size
        while True:
            index = self.buffer.find(FRAME_MAGIC)
            if index < 0:
                # Retain any prefix of the magic split across two notifications.
                del self.buffer[:max(0, len(self.buffer) - start + 1)]
            else:
                del self.buffer[:index]
                if len(self.buffer) >= data_at:
                    reply, echoed, size = FRAME_FIELDS.unpack_from(self.buffer, start)
                    if size != ACK_DATA.size:
                        del self.buffer[0]
                        continue
                    if len(self.buffer) >= crc_at + 4:
                        crc = struct.unpack_from("<I", self.buffer, crc_at)[0]
                        if crc != zlib.crc32(self.buffer[start:crc_at]):
                            del self.buffer[0]
                            continue
                        result = ACK_DATA.unpack_from(self.buffer, data_at)
                        del self.buffer[:crc_at + 4]
                        if (reply, echoed) == (op | 0x80, arg):
                            return result
                        continue
            data = await transport.receive()
            if not data:
                raise OtaError("Link disconnected")
            self.buffer.extend(data)


class BootClient:
    def __init__(self, transport, ack_timeout=3.0, erase_timeout=30.0, attempts=4):
        self.transport = transport
        self.reader = AckReader()
        self.ack_timeout = ack_timeout
        self.erase_timeout = erase_timeout
        self.attempts = attempts

    async def request(self, op, arg=0, data=b""):
        frame = encode_frame(op, arg, data)
        # The first DATA erases application flash. FINISH verifies it in place.
        slow = op in (BEGIN, FINISH) or (op == DATA and arg == 0)
        timeout = self.erase_timeout if slow else self.ack_timeout
        # RUN may already have switched USART1 back to the application's text commands.
        attempts = 1 if op == RUN else self.attempts
        for _ in range(attempts):
            await self.transport.send(frame)
            try:
                status, offset = await asyncio.wait_for(
                    self.reader.read(self.transport, op, arg), timeout)
            except asyncio.TimeoutError:
                continue
            if status:
                reason = STATUS.get(status, "unknown error")
                raise OtaError(f"{OP_NAMES[op]} rejected: {reason} (status {status}, board offset {offset})")
            return offset
        raise OtaError(f"No {OP_NAMES[op]} ACK after {attempts} attempt(s). "
                       "Check the link and bootloader mode (hold PA0 during reset).")

    async def upload(self, header, image, progress):
        await self.request(HELLO)
        offset = await self.request(BEGIN, data=header)
        if offset > len(image) or (offset != len(image) and offset % 4):
            raise OtaError(f"Invalid BEGIN offset {offset}")
        progress(offset, len(image))
        while offset < len(image):
            block = image[offset:offset + BLOCK_SIZE]
            next_offset = await self.request(DATA, offset, block)
            if next_offset != offset + len(block):
                raise OtaError(f"Unexpected DATA offset {next_offset} after byte {offset}")
            offset = next_offset
            progress(offset, len(image))
        if await self.request(FINISH, len(image)) != len(image):
            raise OtaError("Board did not confirm the complete image length")
        try:
            if await self.request(RUN) != len(image):
                raise OtaError("Unexpected RUN offset")
        except Exception as error:
            # FINISH confirmed the on-flash image before RUN could reset the link.
            raise OtaError(f"Image committed. Boot acknowledgement unavailable ({error}). "
                           "Release PA0 and reset to start the verified image.") from error


def bleak_classes():
    try:
        from bleak import BleakClient, BleakScanner
    except ImportError as error:
        raise OtaError("Install BLE support with: python -m pip install bleak") from error
    return BleakClient, BleakScanner


async def scan():
    _, scanner = bleak_classes()
    devices = await scanner.discover(timeout=6, return_adv=True)
    for address, (device, advertisement) in sorted(devices.items()):
        services = [uuid.lower() for uuid in advertisement.service_uuids]
        marker = " [FFE0]" if FFE0 in services else ""
        print(f"{address}  {advertisement.local_name or device.name or '(unnamed)'}{marker}")
    if not devices:
        print("No BLE devices found.")


class BleTransport:
    def __init__(self, client, service, queue):
        self.client = client
        self.queue = queue
        self.notify = service.get_characteristic(FFE1)
        if self.notify is None or "notify" not in self.notify.properties:
            raise OtaError("Device has no FFE1 notification characteristic")
        for uuid in (FFE2, FFE1):
            char = service.get_characteristic(uuid)
            if char and {"write", "write-without-response"}.intersection(char.properties):
                self.writer = char
                self.response = "write-without-response" not in char.properties
                break
        else:
            raise OtaError("Device has no writable FFE2 or FFE1 characteristic")

    async def send(self, frame):
        for at in range(0, len(frame), 20):
            await self.client.write_gatt_char(self.writer, frame[at:at + 20],
                                              response=self.response)
            await asyncio.sleep(0.025)

    async def receive(self):
        return await self.queue.get()


@asynccontextmanager
async def open_ble(address):
    client_class, scanner = bleak_classes()
    device = await scanner.find_device_by_address(address, timeout=12)
    if device is None:
        raise OtaError(f"BLE device {address} was not found")
    queue = asyncio.Queue()
    async with client_class(device, disconnected_callback=lambda _: queue.put_nowait(b"")) as client:
        service = client.services.get_service(FFE0)
        if service is None:
            raise OtaError("Device does not expose the ZX-D30 FFE0 service")
        transport = BleTransport(client, service, queue)
        await client.start_notify(transport.notify, lambda _, data: queue.put_nowait(bytes(data)))
        yield transport


class SerialTransport:
    def __init__(self, port):
        self.port = port

    async def send(self, frame):
        if await asyncio.to_thread(self.port.write, frame) != len(frame):
            raise OtaError("Short serial write")

    async def receive(self):
        while True:
            data = self.port.read(256)
            if data:
                return data
            await asyncio.sleep(0.01)


@asynccontextmanager
async def open_serial(name, baud):
    try:
        import serial
    except ImportError as error:
        raise OtaError("Install serial support with: python -m pip install pyserial") from error
    with serial.Serial(name, baudrate=baud, timeout=0, write_timeout=5) as port:
        yield SerialTransport(port)


async def upload_file(args):
    # Validate everything before opening a connection or asking the board to erase.
    header, image = unpack(args.package.read_bytes())
    last_percent = -5

    def report(offset, total):
        nonlocal last_percent
        percent = 100 * offset // total
        if percent == 100 or percent - last_percent >= 5:
            print(f"{percent:3}%  {offset}/{total} bytes", flush=True)
            last_percent = percent

    connection = open_ble(args.ble) if args.ble else open_serial(args.port, args.baud)
    async with connection as transport:
        print("Connecting to bootloader. Hold PA0 during reset, then release it.", flush=True)
        await BootClient(transport).upload(header, image, report)
    print("Board verified the application and acknowledged RUN.")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    commands.add_parser("scan", help="list nearby BLE addresses (requires bleak)")
    pack = commands.add_parser("pack", help="package a linked WL1 application binary")
    pack.add_argument("--input", type=Path, required=True)
    pack.add_argument("--output", type=Path, required=True)
    pack.add_argument("--header-output", type=Path, help="also write the 32-byte image header")
    upload = commands.add_parser("upload", help="send a validated .ota package")
    upload.add_argument("package", type=Path)
    link = upload.add_mutually_exclusive_group(required=True)
    link.add_argument("--ble", metavar="ADDRESS", help="ZX-D30 BLE address from scan")
    link.add_argument("--port", help="serial / paired SPP port, e.g. COM5 or /dev/rfcomm0")
    upload.add_argument("--baud", type=int, default=9600, help="serial baud rate (default: 9600)")
    args = parser.parse_args()
    try:
        if args.command == "pack":
            paths = [p.resolve() for p in (args.input, args.output, args.header_output) if p]
            if len(paths) != len(set(paths)):
                raise OtaError("Input, package and header output paths must be distinct")
            package = make_package(args.input.read_bytes())
            args.output.write_bytes(package)
            if args.header_output:
                args.header_output.write_bytes(package[:HEADER.size])
        elif args.command == "scan":
            asyncio.run(scan())
        else:
            asyncio.run(upload_file(args))
    except KeyboardInterrupt:
        print("Cancelled. Re-run upload to retry.", file=sys.stderr)
        return 130
    except Exception as error:
        print(f"OTA error: {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
