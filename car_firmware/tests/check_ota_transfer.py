"""Upload a package through the production client to the native bootloader parser."""

import argparse
import asyncio
from pathlib import Path

from test_wl1_ota import application, ota


class PipeTransport:
    def __init__(self, process):
        self.process = process

    async def send(self, frame):
        self.process.stdin.write(frame)
        await self.process.stdin.drain()

    async def receive(self):
        # A notification can split any ACK field across multiple reads.
        return await self.process.stdout.read(7)


async def check(executable, package):
    header, image = ota.unpack(package)
    process = await asyncio.create_subprocess_exec(
        str(executable.resolve()), "--stdio", stdin=asyncio.subprocess.PIPE,
        stdout=asyncio.subprocess.PIPE)
    try:
        await ota.BootClient(PipeTransport(process)).upload(header, image, lambda *_: None)
        if await asyncio.wait_for(process.wait(), 5) != 0:
            raise RuntimeError("Bootloader did not accept RUN")
    finally:
        process.stdin.close()
        if process.returncode is None:
            process.kill()
        await process.wait()
    print(f"Verified {len(image)} application bytes through the Python client and C loader")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("boot_test", type=Path)
    parser.add_argument("package", nargs="?", type=Path)
    args = parser.parse_args()
    package = args.package.read_bytes() if args.package else ota.make_package(application())
    asyncio.run(check(args.boot_test, package))
