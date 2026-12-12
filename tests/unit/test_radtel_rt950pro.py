import random
import struct
import unittest

from chirp import chirp_common
from chirp.drivers import baofeng_uv17Pro
from chirp.drivers import radtel_rt950pro

KEYS = [b"BHT ", b"CO 7", b"A ES", b" EIY", b"M PQ", b"XN Y", b"RVB ",
        b" HQP", b"W RC", b"MS N", b" SAT", b"K DH", b"ZO R", b"C SL",
        b"6RB ", b" JCG", b"PN V", b"J PK", b"EK L", b"I LZ"]


def _key_index_from_send(frame):
    """Key selection, transcribed from the OEM CPS handshake."""
    b4 = frame[4]
    if b4 & 0x20:
        idx = (b4 - 32) * 2 + 1
    else:
        idx = (b4 - 16) * 2
    idx += 1
    return frame[4 + idx]


class FakeRT950(object):
    """Simulates the radio side of the RT-950 Pro clone protocol."""

    IDENT = bytes(range(0x30, 0x40))

    def __init__(self, image):
        self.mem = bytearray(image[:radtel_rt950pro.RADIO_MEM_END])
        self.aprs = bytearray(image[radtel_rt950pro.APRS_OFFSET:
                                    radtel_rt950pro.IDENT_OFFSET])
        self.inbuf = b""
        self.outbuf = b""
        self.key = None
        self.ended = False
        self.timeout = 1

    def log(self, msg):
        pass

    def write(self, data):
        self.inbuf += data
        self._process()

    def read(self, n):
        data, self.outbuf = self.outbuf[:n], self.outbuf[n:]
        return data

    def _crypt(self, data):
        return baofeng_uv17Pro._crypt(self.key, data)

    def _process(self):
        while self.inbuf:
            buf = self.inbuf
            if buf.startswith(b"PROGRAMBT9000U"):
                self.inbuf = buf[14:]
                self.outbuf += b"\x06"
            elif buf[:1] == b"F":
                self.inbuf = buf[1:]
                self.outbuf += self.IDENT
            elif buf[:1] == b"M":
                self.inbuf = buf[1:]
                self.outbuf += b"RT-950".ljust(12, b"\x00")
            elif buf.startswith(b"SEND"):
                if len(buf) < 25:
                    return
                self.key = _key_index_from_send(buf[:25])
                self.inbuf = buf[25:]
                self.outbuf += b"\x06"
            elif buf[:1] in (b"R", b"T"):
                if len(buf) < 4:
                    return
                cmd, addr, size = struct.unpack(">cHB", buf[:4])
                mem = self.mem if cmd == b"R" else self.aprs
                self.inbuf = buf[4:]
                self.outbuf += buf[:4] + self._crypt(
                    bytes(mem[addr:addr + size]))
            elif buf[:1] in (b"W", b"X"):
                if len(buf) < 4:
                    return
                cmd, addr, size = struct.unpack(">cHB", buf[:4])
                if len(buf) < 4 + size:
                    return
                mem = self.mem if cmd == b"W" else self.aprs
                mem[addr:addr + size] = self._crypt(buf[4:4 + size])
                self.inbuf = buf[4 + size:]
                self.outbuf += b"\x06"
            elif buf[:1] == b"E":
                self.inbuf = buf[1:]
                self.ended = True
            else:
                raise Exception("Unexpected data %r" % buf[:8])


class TestRT950ProProtocol(unittest.TestCase):
    def _image(self):
        rnd = random.Random(950)
        img = bytearray(b"\xFF" * radtel_rt950pro.MEM_SIZE)
        ranges = radtel_rt950pro.MEM_RANGES + [
            (radtel_rt950pro.APRS_OFFSET, radtel_rt950pro.IDENT_OFFSET)]
        for start, end in ranges:
            if start == 0:
                continue
            for i in range(start, end):
                img[i] = rnd.randrange(256)
        return img

    def test_send_frame_selects_key_1(self):
        self.assertEqual(
            1, _key_index_from_send(radtel_rt950pro.RT950Pro._cryptsetup))

    def test_download_upload_roundtrip(self):
        img = self._image()
        fake = FakeRT950(img)
        radio = radtel_rt950pro.RT950Pro(fake)
        radio.status_fn = lambda s: None
        radio.sync_in()
        self.assertTrue(fake.ended)
        self.assertEqual(bytes(img), radio.get_mmap().get_packed())

        mem = chirp_common.Memory(42)
        mem.freq = 146520000
        mem.name = "TEST"
        mem.tmode = "Tone"
        mem.rtone = 88.5
        radio.set_memory(mem)

        aprs_off = radtel_rt950pro.APRS_OFFSET
        radio.get_mmap()[aprs_off] = b"\x42"
        fake.ended = False
        radio.sync_out()
        self.assertTrue(fake.ended)
        packed = radio.get_mmap().get_packed()
        self.assertEqual(packed[:aprs_off], bytes(fake.mem))
        self.assertEqual(packed[aprs_off:radtel_rt950pro.IDENT_OFFSET],
                         bytes(fake.aprs))
        self.assertEqual(0x42, fake.aprs[0])

        raw = bytes(fake.mem[41 * 32:42 * 32])
        self.assertEqual(b"\x00\x20\x65\x14", raw[0:4])   # 146.52000 BCD
        self.assertEqual(struct.pack("<H", 885), raw[10:12])
        self.assertEqual(b"TEST" + b"\xFF" * 8, raw[20:32])

    def test_old_image_does_not_write_aprs(self):
        from chirp import memmap
        img = self._image()
        fake = FakeRT950(img)
        before = bytes(fake.aprs)
        radio = radtel_rt950pro.RT950Pro(None)
        radio._mmap = memmap.MemoryMapBytes(
            bytes(img[:radtel_rt950pro.RADIO_MEM_END]))
        radio.process_mmap()
        self.assertFalse(radio._has_aprs)
        self.assertEqual(radtel_rt950pro.MEM_SIZE,
                         len(radio.get_mmap().get_packed()))
        radio.pipe = fake
        radio.status_fn = lambda s: None
        radio.sync_out()
        self.assertEqual(before, bytes(fake.aprs))
        self.assertTrue(fake.ended)

    def test_old_image_stays_old_after_save(self):
        import os
        import tempfile
        from chirp import memmap
        img = self._image()
        radio = radtel_rt950pro.RT950Pro(None)
        radio._mmap = memmap.MemoryMapBytes(
            bytes(img[:radtel_rt950pro.RADIO_MEM_END]))
        radio.process_mmap()
        fd, path = tempfile.mkstemp(suffix=".img")
        os.close(fd)
        try:
            radio.save_mmap(path)
            self.assertEqual(radtel_rt950pro.MEM_SIZE,
                             len(radio.get_mmap().get_packed()))
            again = radtel_rt950pro.RT950Pro(path)
            self.assertFalse(again._has_aprs)
            fake = FakeRT950(img)
            before = bytes(fake.aprs)
            again.pipe = fake
            again.status_fn = lambda s: None
            again.sync_out()
            self.assertEqual(before, bytes(fake.aprs))
        finally:
            os.remove(path)

    def test_progress_never_passes_max(self):
        fake = FakeRT950(self._image())
        radio = radtel_rt950pro.RT950Pro(fake)
        seen = []
        radio.status_fn = lambda s: seen.append((s.cur, s.max))
        radio.sync_in()
        radio.sync_out()
        self.assertTrue(all(cur <= mx for cur, mx in seen))
        self.assertEqual(seen[-1][0], seen[-1][1])

    def test_retries_bad_blocks(self):
        img = self._image()
        fake = FakeRT950(img)
        orig = fake._process
        state = {"read": 0, "write": 0}

        def process():
            buf = fake.inbuf
            if buf[:3] == b"R\x90\x00" and not state["read"]:
                state["read"] = 1
                fake.inbuf = buf[4:]
                fake.outbuf += b"garbage"
                return
            if buf[:3] == b"W\x90\x00" and len(buf) >= 0x84 \
                    and not state["write"]:
                state["write"] = 1
                fake.inbuf = buf[0x84:]
                return
            orig()
        fake._process = process
        radio = radtel_rt950pro.RT950Pro(fake)
        radio.status_fn = lambda s: None
        radio.sync_in()
        self.assertEqual(bytes(img), radio.get_mmap().get_packed())
        radio.sync_out()
        self.assertEqual(state, {"read": 1, "write": 1})
        self.assertEqual(bytes(img[:radtel_rt950pro.RADIO_MEM_END]),
                         bytes(fake.mem))

    def test_ident_not_stored_or_logged(self):
        img = self._image()
        fake = FakeRT950(img)
        radio = radtel_rt950pro.RT950Pro(fake)
        radio.status_fn = lambda s: None
        with self.assertLogs(radtel_rt950pro.LOG, "DEBUG") as logs:
            radio.sync_in()
        packed = radio.get_mmap().get_packed()
        self.assertEqual(b"\xFF" * radtel_rt950pro.IDENT_SIZE,
                         packed[radtel_rt950pro.IDENT_OFFSET:])
        self.assertNotIn(FakeRT950.IDENT, packed)
        text = "\n".join(logs.output)
        self.assertNotIn(FakeRT950.IDENT.decode("ascii")[:8], text)
        self.assertNotIn("30 31 32 33", text)

    def test_wrong_model_rejected(self):
        fake = FakeRT950(self._image())
        orig = fake._process

        def process():
            if fake.inbuf[:1] == b"M":
                fake.inbuf = fake.inbuf[1:]
                fake.outbuf += b"RT-900".ljust(12, b"\x00")
            else:
                orig()
        fake._process = process
        radio = radtel_rt950pro.RT950Pro(fake)
        radio.status_fn = lambda s: None
        self.assertRaises(Exception, radio.sync_in)


class TestRT950ProSettings(unittest.TestCase):
    def setUp(self):
        from chirp import memmap
        self.radio = radtel_rt950pro.RT950Pro(None)
        self.radio._mmap = memmap.MemoryMapBytes(
            b"\xFF" * radtel_rt950pro.MEM_SIZE)
        self.radio.process_mmap()

    def _apply(self, changes):
        settings = self.radio.get_settings()
        for element in self.radio._walk(settings):
            if element.get_name() in changes:
                element.value = changes[element.get_name()]
        self.radio.set_settings(settings)
        return self.radio.get_mmap().get_packed()

    def test_unchanged_settings_preserve_bytes(self):
        before = self.radio.get_mmap().get_packed()
        self.radio.set_settings(self.radio.get_settings())
        self.assertEqual(before, self.radio.get_mmap().get_packed())

    def test_dtmf_groups_limited_to_15(self):
        names = [e.get_name() for e in
                 self.radio._walk(self.radio.get_settings())]
        groups = [n for n in names if n.startswith("dtmfcodes/")]
        self.assertEqual(["dtmfcodes/%i.code" % i for i in range(15)],
                         groups)
        self.assertIn("dtmf.pttid", names)
        self.assertIn("settings1.pttid", names)
        hidden = bytes(range(16, 16 + 7 * 16))
        start = 0xA020 + 15 * 16
        self.radio.get_mmap()[start] = hidden
        self._apply({"dtmfcodes/0.code": "123"})
        packed = self.radio.get_mmap().get_packed()
        self.assertEqual(hidden, packed[start:start + len(hidden)])

    def test_unknown_fields_preserved(self):
        import re
        from chirp import memmap
        rnd = random.Random(7)
        img = bytearray(rnd.randrange(256)
                        for _ in range(radtel_rt950pro.MEM_SIZE))
        for n in range(990):
            # Valid BCD frequencies so channels are not empty
            img[n * 32:n * 32 + 8] = b"\x00\x00\x45\x14" * 2
            img[n * 32 + 8:n * 32 + 12] = bytes(4)   # no tones
        radio = radtel_rt950pro.RT950Pro(None)
        radio._mmap = memmap.MemoryMapBytes(bytes(img))
        radio.process_mmap()
        pat = re.compile(r"^(unknown\w*|unused|u[0-9a-f]{2})$")

        def unknowns(obj, path=""):
            out = {}
            for key, val in obj.items():
                name = "%s.%s" % (path, key)
                if pat.match(key):
                    # get_raw() of a bit field returns the whole byte,
                    # so compare bit fields by value.
                    try:
                        out[name] = int(val)
                    except (TypeError, ValueError):
                        out[name] = val.get_raw()
                elif hasattr(val, "items"):
                    out.update(unknowns(val, name))
            return out

        before = unknowns(radio._memobj)
        self.assertTrue(before)
        for n in (1, 500, 990):
            mem = radio.get_memory(n)
            mem.name = "X%i" % n
            radio.set_memory(mem)
        settings = radio.get_settings()
        for element in radio._walk(settings):
            value = element.value
            if hasattr(value, "get_options"):
                opts = value.get_options()
                value.set_value(opts[(opts.index(str(value)) + 1)
                                     % len(opts)])
        radio.set_settings(settings)
        after = unknowns(radio._memobj)
        # The CPS writes these packed bytes whole, clearing their unused
        # bits, so the driver does too.
        cleared = {".settings1.u1a"} | {
            ".vfo.%i.%s" % (i, f) for i in range(3)
            for f in ("unknown2", "unknown4")}
        changed = [k for k in before
                   if before[k] != after[k] and k not in cleared]
        self.assertEqual([], changed)

    def test_settings_encoding(self):
        img = self._apply({
            "settings1.sql": "Level 3",
            "settings1.workmodeb": "VFO Mode",
            "settings2.key0l": "Spectrum",
            "settings3.key5l": "Roger",
            "settings3.scanlow": 144,
            "settings3.scanhigh": 148,
            "dtmf.curid": "123",
            "dtmfcodes/1.code": "A*#",
            "zones/0.name": "HOME",
        })
        self.assertEqual(0x03, img[0x9000])           # sql, whole byte
        self.assertEqual(0x33, img[0x901A])           # B = 0, bits 7-6 clear
        self.assertEqual(0x04, img[0x903B])           # key0 long = 4
        self.assertEqual(0x15, img[0x9040])           # key5 long = 21
        self.assertEqual(b"\x90\x00\x94\x00", img[0x9049:0x904D])
        self.assertEqual(b"\x01\x02\x03\xFF\xFF", img[0xA000:0xA005])
        self.assertEqual(b"\x0A\x0E\x0F\xFF\xFF\xFF", img[0xA030:0xA036])
        self.assertEqual(b"HOME" + b"\xFF" * 8, img[0xC000:0xC00C])

    def test_aprs_encoding(self):
        img = self._apply({
            "aprs.callsign": "KM6ZJE",
            "aprs.ssid": "7",
            "aprs.aprsswitch": "Off",
            "aprs.northsouth": "N",
            "aprs.eastwest": "W",
            "aprs.latdeg": 34,
            "aprs.latmin": 3,
            "aprs.latsec": 15,
            "aprs.londeg": 118,
            "aprs.altitude": -12,
            "aprs.timezone": "UTC-7",
            "aprs.usericon": "Police (2)",
            "aprs.path1": "WIDE2",
            "aprs.message": "Hello",
        })
        base = radtel_rt950pro.APRS_OFFSET
        aprs = img[base:base + radtel_rt950pro.APRS_SIZE]
        self.assertEqual(0, aprs[0x00])
        self.assertEqual(5, aprs[0x06])
        self.assertEqual(b"N", aprs[0x07:0x08])
        self.assertEqual(bytes([3, 34, 15]), aprs[0x08:0x0B])
        self.assertEqual(b"W", aprs[0x0B:0x0C])
        self.assertEqual(118, aprs[0x0D])
        self.assertEqual(b"\xF4\xFF", aprs[0x0F:0x11])
        self.assertEqual(b"KM6ZJE", aprs[0x11:0x17])
        self.assertEqual(7, aprs[0x17])
        self.assertEqual(46, aprs[0x1B])
        self.assertEqual(b"WIDE2\xFF", aprs[0x2B:0x31])
        self.assertEqual(b"Hello" + b"\xFF" * 35, aprs[0x4F:0x77])

        values = {e.get_name(): str(e.value)
                  for e in self.radio._walk(self.radio.get_settings())}
        self.assertEqual("KM6ZJE", values["aprs.callsign"])
        self.assertEqual("-12", values["aprs.altitude"])
        self.assertEqual("Hello", values["aprs.message"])

    def test_no_aprs_settings_without_aprs_data(self):
        from chirp import memmap
        self.radio._mmap = memmap.MemoryMapBytes(
            b"\xFF" * radtel_rt950pro.RADIO_MEM_END)
        self.radio.process_mmap()
        names = [e.get_name()
                 for e in self.radio._walk(self.radio.get_settings())]
        self.assertFalse([n for n in names if n.startswith("aprs.")])

    def test_vfo_encoding(self):
        img = self._apply({
            "vfo/1.freq": "145.525",
            "vfo/1.offset": "0.6",
            "vfo/1.sftd": "-",
            "vfo/1.rxtone": "88.5 Hz",
            "vfo/1.txtone": "D023I",
            "vfo/1.step": "25.0 kHz",
        })
        base = 0x8020
        self.assertEqual(bytes([1, 4, 5, 5, 2, 5, 0, 0]),
                         img[base:base + 8])
        self.assertEqual(struct.pack("<HH", 885, 106),
                         img[base + 8:base + 12])
        self.assertEqual(0x20, img[base + 14] & 0xF0)  # sftd 2, 7-6 clear
        self.assertEqual(0, img[base + 18])            # band follows freq: VHF
        self.assertEqual(0x07, img[base + 19])         # step index 7
        self.assertEqual(bytes([0, 0, 0, 6, 0, 0, 0]),
                         img[base + 20:base + 27])

        settings = self.radio.get_settings()
        values = {e.get_name(): str(e.value)
                  for e in self.radio._walk(settings)}
        self.assertEqual("145.525000", values["vfo/1.freq"])
        self.assertEqual("D023I", values["vfo/1.txtone"])


class TestRT950ProEncoding(unittest.TestCase):
    def test_tones(self):
        self.assertEqual(("Tone", 67.0, None),
                         radtel_rt950pro._decode_tone(670))
        self.assertEqual(("DTCS", 23, "N"),
                         radtel_rt950pro._decode_tone(1))
        self.assertEqual(("DTCS", 754, "R"),
                         radtel_rt950pro._decode_tone(210))
        for code in radtel_rt950pro.DTCS_CODES:
            for pol in "NR":
                val = radtel_rt950pro._encode_tone("DTCS", code, pol)
                self.assertEqual(("DTCS", code, pol),
                                 radtel_rt950pro._decode_tone(val))


class TestRT950ProZones(unittest.TestCase):
    def setUp(self):
        from chirp import memmap
        self.radio = radtel_rt950pro.RT950Pro(None)
        self.radio._mmap = memmap.MemoryMapBytes(
            b"\xFF" * radtel_rt950pro.MEM_SIZE)
        self.radio.process_mmap()

    def _zone_mode(self, on):
        self.radio._memobj.settings2.dividech = 0 if on else 1

    def test_mode_follows_radio_setting(self):
        # Erased byte (0xFF) reads as All Channel Mode, as in the CPS.
        self.assertFalse(self.radio.get_features().has_sub_devices)
        self._zone_mode(True)
        self.assertTrue(self.radio.get_features().has_sub_devices)
        self._zone_mode(False)
        self.assertFalse(self.radio.get_features().has_sub_devices)

    def test_no_image_is_one_list(self):
        radio = radtel_rt950pro.RT950Pro(None)
        self.assertFalse(radio.get_features().has_sub_devices)

    def test_zone_names_and_bounds(self):
        self._zone_mode(True)
        self.radio._memobj.zones[0].name.set_raw(b"HOME".ljust(12, b"\x00"))
        zones = self.radio.get_sub_devices()
        self.assertEqual(10, len(zones))
        self.assertEqual("Zone 1 HOME", zones[0].VARIANT)
        self.assertEqual("Zone 10", zones[9].VARIANT)
        rf = zones[3].get_features()
        self.assertEqual((1, 99), rf.memory_bounds)
        self.assertFalse(rf.has_settings)
        self.assertFalse(rf.has_sub_devices)

    def test_channel_mapping(self):
        zones = self.radio.get_sub_devices()
        for zone, number, parent in ((0, 1, 1), (0, 99, 99), (1, 1, 100),
                                     (9, 1, 892), (9, 99, 990)):
            mem = chirp_common.Memory(number)
            mem.freq = 146000000 + parent * 12500
            mem.name = "Z%iC%i" % (zone, number)
            zones[zone].set_memory(mem)

            back = zones[zone].get_memory(number)
            self.assertEqual(number, back.number)
            self.assertEqual(mem.freq, back.freq)
            self.assertEqual(mem.name, back.name)
            self.assertEqual(mem.freq, self.radio.get_memory(parent).freq)
            # The caller's memory is not renumbered.
            self.assertEqual(number, mem.number)

        zones[1].erase_memory(1)
        self.assertTrue(self.radio.get_memory(100).empty)
        self.assertFalse(self.radio.get_memory(99).empty)

    def test_zone_shares_parent_image(self):
        zones = self.radio.get_sub_devices()
        self.assertIs(self.radio._mmap, zones[4]._mmap)
        self.assertIs(self.radio._memobj, zones[4]._memobj)


class TestRT950ProModulation(unittest.TestCase):
    def setUp(self):
        from chirp import memmap
        self.radio = radtel_rt950pro.RT950Pro(None)
        self.radio._mmap = memmap.MemoryMapBytes(
            b"\xFF" * radtel_rt950pro.MEM_SIZE)
        self.radio.process_mmap()

    def _values(self):
        return {e.get_name(): str(e.value)
                for e in self.radio._walk(self.radio.get_settings())}

    def _apply(self, changes):
        settings = self.radio.get_settings()
        found = set()
        for element in self.radio._walk(settings):
            if element.get_name() in changes:
                element.value = changes[element.get_name()]
                found.add(element.get_name())
        self.assertEqual(set(changes), found)
        self.radio.set_settings(settings)
        return self.radio.get_mmap().get_packed()

    def test_layout(self):
        settings = self.radio.get_settings()
        top = [g for g in settings if g.get_name() == "modulation"][0]
        self.assertEqual("FM/AM/SSB Modulation", top.get_shortname())
        bands = [e.get_shortname() for e in top
                 if e.get_name().startswith("mod_")]
        self.assertEqual(["FM", "AM", "SSB"], bands)
        values = self._values()
        # Erased slots show what the CPS shows.
        self.assertEqual("64.00", values["modch/fm/0.freq"])
        self.assertEqual("153", values["modch/am/0.freq"])
        self.assertEqual("150", values["modch/ssb/0.freq"])
        self.assertEqual("", values["modch/fm/1.freq"])
        self.assertEqual("3.0 kHz", values["modch/ssb/1.bandwidth"])
        self.assertNotIn("modch/fm/0.name", values)

    def test_encoding(self):
        img = self._apply({
            "modulation.workmode": "VFO Mode",
            "modulation.modmode": "USB",
            "modulation.amstep": "10 kHz",
            "modulation.amrxgain": "AGC",
            "modulation.ssbstep": "1000 kHz",
            "modulation.ssbrxgain": "-35 dB",
            "modch/fm/0.freq": "88.5",
            "modch/fm/2.freq": "101.10",
            "modch/fm/2.name": "NEWS",
            "modch/am/15.freq": "26100",
            "modch/ssb/1.freq": "14230",
            "modch/ssb/1.bandwidth": "2.2 kHz",
            "modch/ssb/1.beat": "-150",
            "modch/ssb/1.name": "20M SSTV",
        })
        mod = img[0xB000:0xB100]
        self.assertEqual(struct.pack("<H", 8850), mod[0x00:0x02])
        self.assertEqual(struct.pack("<H", 10110), mod[0x04:0x06])
        self.assertEqual(0xFF, mod[0x20])           # current CH: hidden
        self.assertEqual(0, mod[0x21])
        self.assertEqual(struct.pack("<H", 26100), mod[0x40:0x42])
        self.assertEqual(3, mod[0x43])
        self.assertEqual(0, mod[0x44])
        ssb1 = 0x45 + 5
        self.assertEqual(struct.pack("<HBh", 14230, 3, -150),
                         mod[ssb1:ssb1 + 5])
        self.assertEqual(0xFF, mod[0x95])
        self.assertEqual(5, mod[0x96])
        self.assertEqual(2, mod[0x97])
        self.assertEqual(36, mod[0x98])
        self.assertEqual(b"\xFF" * (0x100 - 0x99), mod[0x99:])

        names = img[0xD000:0xD300]
        self.assertEqual(b"NEWS" + b"\xFF" * 8, names[2 * 16:2 * 16 + 12])
        self.assertEqual(b"20M SSTV" + b"\xFF" * 4,
                         names[(32 + 1) * 16:(32 + 1) * 16 + 12])

        values = self._values()
        self.assertEqual("88.50", values["modch/fm/0.freq"])
        self.assertEqual("101.10", values["modch/fm/2.freq"])
        self.assertEqual("NEWS", values["modch/fm/2.name"])
        self.assertEqual("-150", values["modch/ssb/1.beat"])
        self.assertEqual("USB", values["modulation.modmode"])

    def test_clearing_a_channel(self):
        self._apply({"modch/ssb/4.freq": "7100",
                     "modch/ssb/4.bandwidth": "0.5 kHz",
                     "modch/ssb/4.beat": "500",
                     "modch/ssb/4.name": "40M"})
        img = self._apply({"modch/ssb/4.freq": ""})
        ssb4 = 0xB000 + 0x45 + 4 * 5
        self.assertEqual(struct.pack("<HBh", 0, 4, 0), img[ssb4:ssb4 + 5])
        name = 0xD000 + (32 + 4) * 16
        self.assertEqual(b"\xFF" * 12, img[name:name + 12])

        # A blank current frequency becomes the bottom of the band.
        img = self._apply({"modch/am/0.freq": ""})
        self.assertEqual(struct.pack("<H", 153), img[0xB022:0xB024])

    def test_ranges(self):
        from chirp.settings import InvalidValueError
        for name, value in (("modch/fm/1.freq", "63.99"),
                            ("modch/fm/1.freq", "108.01"),
                            ("modch/am/1.freq", "300"),
                            ("modch/am/1.freq", "2000"),
                            ("modch/ssb/1.freq", "30001"),
                            ("modch/am/1.freq", "1.5")):
            with self.assertRaises(InvalidValueError, msg=value):
                self._apply({name: value})
        for value in ("153", "279", "520", "1710", "2300", "26100"):
            self._apply({"modch/am/1.freq": value})

    def test_new_ssb_channel_gets_defaults(self):
        # Erased bytes would read as 2.2 kHz and -1 Hz; filling in only
        # the frequency must store the 3.0 kHz / 0 Hz that were shown.
        img = self._apply({"modch/ssb/2.freq": "14230"})
        ssb2 = 0xB000 + 0x45 + 2 * 5
        self.assertEqual(struct.pack("<HBh", 14230, 4, 0),
                         img[ssb2:ssb2 + 5])
        # Settings changed together with the frequency still apply.
        img = self._apply({"modch/ssb/3.freq": "7200",
                           "modch/ssb/3.bandwidth": "2.2 kHz",
                           "modch/ssb/3.beat": "100"})
        ssb3 = 0xB000 + 0x45 + 3 * 5
        self.assertEqual(struct.pack("<HBh", 7200, 3, 100),
                         img[ssb3:ssb3 + 5])


class TestRT950ProGeminiReview(unittest.TestCase):
    """Fixes from the CPS comparison review."""

    def setUp(self):
        from chirp import memmap
        self.radio = radtel_rt950pro.RT950Pro(None)
        self.radio._mmap = memmap.MemoryMapBytes(
            b"\xFF" * radtel_rt950pro.MEM_SIZE)
        self.radio.process_mmap()

    def _names(self):
        return [e.get_name()
                for e in self.radio._walk(self.radio.get_settings())]

    def _apply(self, changes):
        settings = self.radio.get_settings()
        for element in self.radio._walk(settings):
            if element.get_name() in changes:
                element.value = changes[element.get_name()]
        self.radio.set_settings(settings)
        return self.radio.get_mmap().get_packed()

    def test_cps_hidden_settings_not_shown(self):
        names = self._names()
        for hidden in ("settings2.wxch", "settings1.workband",
                       "modulation.fmcurch", "modulation.amcurch",
                       "modulation.ssbcurch", "vfo/0.band"):
            self.assertNotIn(hidden, names)

    def test_vfo_band_follows_frequency(self):
        img = self._apply({"vfo/2.freq": "446.0"})
        self.assertEqual(1, img[0x8040 + 18])
        img = self._apply({"vfo/2.freq": "146.0"})
        self.assertEqual(0, img[0x8040 + 18])

    def test_narrow_am(self):
        mem = chirp_common.Memory(5)
        mem.freq = 121500000
        mem.mode = "NAM"
        self.radio.set_memory(mem)
        raw = self.radio.get_mmap()[4 * 32:5 * 32]
        self.assertEqual(0x41, raw[15] & 0x41)
        self.assertEqual("NAM", self.radio.get_memory(5).mode)
        mem.mode = "AM"
        self.radio.set_memory(mem)
        self.assertEqual("AM", self.radio.get_memory(5).mode)

    def test_erased_options_read_like_cps(self):
        mem = chirp_common.Memory(1)
        mem.freq = 146520000
        self.radio.set_memory(mem)
        _mem = self.radio._memobj.memory[0]
        _mem.txpower = 0xF
        _mem.pttid = 0xF
        _mem.scramble = 0xF
        mem = self.radio.get_memory(1)
        self.assertEqual("High", str(mem.power))          # 15 % 3 = 0
        extra = {s.get_name(): str(s.value) for s in mem.extra}
        self.assertEqual("Both", extra["pttid"])          # 15 % 4 = 3
        self.assertEqual("Scramble 6", extra["scramble"])  # 15 % 9 = 6

    def test_bad_tones_read_as_none(self):
        dec = radtel_rt950pro._decode_tone
        self.assertEqual(("", None, None), dec(0xFF00))
        self.assertEqual(("", None, None), dec(0x0100))
        self.assertEqual(("Tone", 88.5, None), dec(885))
        self.assertEqual(("DTCS", 23, "N"), dec(1))

    def test_tx_frequency_limits(self):
        import builtins
        if not hasattr(builtins, "_"):
            builtins._ = lambda text: text   # CHIRP's gettext hook
        mem = chirp_common.Memory(1)
        mem.freq = 999000000
        mem.duplex = "+"
        mem.offset = 5000000
        errs = [m for m in self.radio.validate_memory(mem)
                if isinstance(m, chirp_common.ValidationError)]
        self.assertTrue(errs)
        mem.freq = 146000000
        mem.duplex = "-"
        mem.offset = 200000000
        errs = [m for m in self.radio.validate_memory(mem)
                if isinstance(m, chirp_common.ValidationError)]
        self.assertTrue(errs)

    def test_fhss_checked_with_tx_off(self):
        mem = chirp_common.Memory(1)
        mem.freq = 146520000
        self.radio.set_memory(mem)
        mem = self.radio.get_memory(1)
        mem.duplex = "off"
        for s in mem.extra:
            if s.get_name() == "fhss_code":
                s.value = "FFFFFF"
        errs = [m for m in self.radio.validate_memory(mem)
                if isinstance(m, chirp_common.ValidationError)]
        self.assertTrue(errs)

    def test_names_stop_at_first_terminator(self):
        self.radio._memobj.zones[0].name.set_raw(b"HOME\x00PEATER\xFF")
        values = {e.get_name(): str(e.value)
                  for e in self.radio._walk(self.radio.get_settings())}
        self.assertEqual("HOME", values["zones/0.name"])

    def test_empty_modulation_channel_ignores_other_fields(self):
        img = self._apply({"modch/ssb/3.name": "ORPHAN",
                           "modch/ssb/3.beat": 100,
                           "modch/fm/4.name": "ORPHAN"})
        self.assertEqual(b"\xFF" * 16, img[0xD000 + 35 * 16:
                                           0xD000 + 36 * 16])
        self.assertEqual(b"\xFF" * 16, img[0xD000 + 4 * 16:
                                           0xD000 + 5 * 16])
        # Clearing the frequency and renaming in one save leaves it empty
        self._apply({"modch/fm/4.freq": "100.0", "modch/fm/4.name": "A"})
        img = self._apply({"modch/fm/4.freq": "", "modch/fm/4.name": "B"})
        self.assertEqual(b"\xFF" * 12, img[0xD000 + 4 * 16:
                                           0xD000 + 4 * 16 + 12])

    def test_dtmf_lowercase_and_bad_characters(self):
        img = self._apply({"dtmfcodes/0.code": "ab*"})
        self.assertEqual(b"\x0A\x0B\x0E", img[0xA020:0xA023])
        with self.assertRaises(radtel_rt950pro.InvalidValueError):
            self.radio._encode_digits("12X", radtel_rt950pro.DTMF_CHARS, 6)

    def test_scan_range_and_position_checks(self):
        self._apply({"settings3.scanlow": 140, "settings3.scanhigh": 150})
        before = self.radio.get_mmap().get_packed()
        with self.assertRaises(radtel_rt950pro.InvalidValueError):
            self._apply({"settings3.scanlow": 160})
        self.assertEqual(before, self.radio.get_mmap().get_packed())
        _aprs = self.radio._memobj.aprs
        _aprs.latdeg, _aprs.latmin, _aprs.latsec = 90, 0, 0
        with self.assertRaises(radtel_rt950pro.InvalidValueError):
            self._apply({"aprs.latmin": 1})

    def test_odd_stored_values_do_not_block_saves(self):
        # Erased image: scan low/high are both 0xFFFF and position bytes
        # 0xFF. Saving an unrelated setting must still work.
        self._apply({"settings1.beep": "On"})

    def test_zone_uses_parent_pipe(self):
        self.radio._memobj.settings2.dividech = 0
        self.radio.pipe = object()
        zone = self.radio.get_sub_devices()[3]
        self.assertIs(self.radio.pipe, zone.pipe)

    def test_checks_use_displayed_values(self):
        # Erased image: scan low/high are 0xFFFF, shown as 999.
        self._apply({"settings3.scanhigh": 999})
        # Latitude degrees 0xFF is shown as 90, so 90 deg 10 min fails.
        with self.assertRaises(radtel_rt950pro.InvalidValueError):
            self._apply({"aprs.latmin": 10})


class TestRT950ProRetries(unittest.TestCase):
    def test_gives_up_after_three_tries(self):
        class Dead(object):
            timeout = 1

            def __init__(self):
                self.writes = 0

            def write(self, data):
                self.writes += 1

            def read(self, n):
                return b""

            def log(self, msg):
                pass

        radio = radtel_rt950pro.RT950Pro(None)
        radio.pipe = Dead()
        with self.assertLogs(radtel_rt950pro.LOG, "DEBUG") as logs:
            with self.assertRaises(radtel_rt950pro.errors.RadioError):
                radtel_rt950pro._read_block(radio, 0x9000, 0x80)
        self.assertEqual(3, radio.pipe.writes)
        text = "\n".join(logs.output)
        self.assertIn("attempt 3", text)
        self.assertNotIn("attempt 4", text)
