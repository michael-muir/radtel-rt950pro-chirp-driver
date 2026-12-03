"""Build a synthetic CHIRP test image for the Radtel RT-950 Pro driver.

Run from the chirp checkout root:
    python ../tools/make_test_image.py tests/images/Radtel_RT-950_Pro.img
"""
import sys

from chirp import chirp_common, memmap
from chirp.drivers import radtel_rt950pro


def main(path):
    radio = radtel_rt950pro.RT950Pro(None)
    radio._mmap = memmap.MemoryMapBytes(b"\xFF" * radio._memsize)
    radio.process_mmap()

    for i, name in enumerate(["ZONE A", "ZONE B"]):
        radio._memobj.zones[i].name.set_raw(
            name.encode().ljust(12, b"\x00"))

    def add(number, freq, **kw):
        m = chirp_common.Memory(number)
        m.freq = freq
        for k, v in kw.items():
            setattr(m, k, v)
        radio.set_memory(m)

    add(1, 146520000, name="CALL 2M")
    add(2, 446000000, name="CALL 70CM", mode="NFM",
        power=radtel_rt950pro.POWER_LEVELS[2])
    add(3, 147000000, name="RPT +", duplex="+", offset=600000,
        tmode="Tone", rtone=100.0)
    add(4, 444000000, name="RPT -", duplex="-", offset=5000000,
        tmode="TSQL", ctone=123.0, rtone=123.0)
    add(5, 145500000, name="DCS", tmode="DTCS", dtcs=23, dtcs_polarity="NR")
    add(6, 162400000, name="WX", duplex="off")
    add(7, 120500000, name="AIR", mode="AM", duplex="off")
    add(8, 146000000, name="SPLIT", duplex="split", offset=446000000,
        skip="S")
    add(100, 462562500, name="ZONE2 CH1", mode="NFM",
        power=radtel_rt950pro.POWER_LEVELS[1])
    add(990, 440000000, name="LAST")

    radio.save_mmap(path)
    print("wrote", path)


if __name__ == "__main__":
    main(sys.argv[1])
