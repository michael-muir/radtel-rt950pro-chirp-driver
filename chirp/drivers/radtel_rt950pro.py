# Copyright 2026 Michael Muir, KM6ZJE
#
# CHIRP driver for the Radtel RT-950 Pro
#
# The protocol and memory layout were derived from the OEM programming
# software (RT-950PRO CPS v1.3.3). The radio belongs to the same family as
# the Baofeng UV-17Pro and Radtel RT-900, and uses the same 4-byte rolling
# XOR "encryption" scheme (see baofeng_uv17Pro._crypt).
#
# This program is free software: you can redistribute it and/or modify
# it under the terms of the GNU General Public License as published by
# the Free Software Foundation, either version 3 of the License, or
# (at your option) any later version.
#
# This program is distributed in the hope that it will be useful,
# but WITHOUT ANY WARRANTY; without even the implied warranty of
# MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
# GNU General Public License for more details.
#
# You should have received a copy of the GNU General Public License
# along with this program.  If not, see <http://www.gnu.org/licenses/>.

import logging
import re
import struct

from chirp import (
    bitwise,
    chirp_common,
    directory,
    errors,
    memmap,
    util,
)
from chirp.drivers import baofeng_uv17Pro
from chirp.settings import (
    InvalidValueError,
    RadioSetting,
    RadioSettingGroup,
    RadioSettings,
    RadioSettingSubGroup,
    RadioSettingValueBoolean,
    RadioSettingValueInteger,
    RadioSettingValueList,
    RadioSettingValueString,
)

LOG = logging.getLogger(__name__)

# Protocol notes (from the OEM CPS, class KDH.RWDataOperation):
#
#   PC -> "PROGRAMBT9000U"        radio -> 0x06
#   PC -> "F"                     radio -> 16 bytes (read and discarded)
#   PC -> "M"                     radio -> 12 bytes, model "RT-950" NUL padded
#   PC -> "SEND" + 21 bytes       radio -> 0x06   (selects XOR key)
#   PC -> "R" addrH addrL 0x80    radio -> "R" addrH addrL 0x80 + 128 bytes
#   PC -> "W" addrH addrL 0x80 + 128 bytes          radio -> 0x06
#   PC -> "E"                     (end of session)
#
# All data blocks are XOR-scrambled with key "CO 7" (index 1), which is
# what the fixed SEND frame below selects.

MEM_FORMAT = """
struct memory {
  lbcd rxfreq[4];     // 00-03  RX frequency, 10 Hz units
  lbcd txfreq[4];     // 04-07  TX frequency, 10 Hz units
  ul16 rxtone;        // 08-09  RX CTCSS (0.1 Hz) / DCS index
  ul16 txtone;        // 0A-0B  TX CTCSS (0.1 Hz) / DCS index
  u8 unknown0:4,      // 0C
     scode:4;         //        Signalling group (0-14 = 1-15)
  u8 unknown1:4,      // 0D
     pttid:4;         //        PTT-ID (0-3)
  u8 scramble:4,      // 0E     Scrambler (0 = off, 1-8)
     txpower:4;       //        Power (0 = High, 1 = Middle, 2 = Low)
  u8 learning:1,      // 0F     FHSS learning
     narrow:1,        //        Bandwidth (0 = wide, 1 = narrow)
     encrypt:2,       //        Encryption (0 = off, 1-3)
     bcl:1,           //        Busy channel lockout
     scan:1,          //        Scan add
     unknown2:1,
     am:1;            //        RX modulation (0 = FM, 1 = AM)
  ul24 fhss_code;     // 10-12  FHSS code
  u8 fhss_flag;       // 13     0xA0 when FHSS code set, 0xFF otherwise
  char name[12];      // 14-1F  Name (GB2312, 0xFF padded)
};

struct vfo {
  u8 freq[8];         // 00-07  frequency, one decimal digit per byte
  ul16 rxtone;        // 08-09
  ul16 txtone;        // 0A-0B
  u8 unknown0;        // 0C
  u8 bcl;             // 0D     Busy channel lockout
  u8 unknown2:2,      // 0E
     sftd:2,          //        Offset direction (0 none, 1 +, 2 -)
     scode:4;         //        Signalling group
  u8 unknown3;        // 0F
  u8 scramble:4,      // 10
     txpower:4;
  u8 learning:1,      // 11
     narrow:1,
     encrypt:2,
     unknown4:2,
     am:2;            //        RX modulation (0 FM, 1 AM)
  u8 band;            // 12     0 VHF, 1 UHF (set from the frequency)
  u8 step;            // 13     Tuning step index
  u8 offset[7];       // 14-1A  offset, one digit per byte, 100 Hz units
  u8 unknown7[5];     // 1B-1F
};

#seekto 0x0000;
struct memory memory[990];

#seekto 0x8000;
struct vfo vfo[3];

#seekto 0x9000;
struct {
  u8 sql;            // 9000
  u8 save;           // 9001
  u8 vox;            // 9002
  u8 abr;            // 9003 auto backlight
  u8 tdr;            // 9004
  u8 tot;            // 9005
  u8 beep;           // 9006
  u8 voice;          // 9007
  u8 language;       // 9008
  u8 dtmfst;         // 9009
  u8 scanmode;       // 900A
  u8 pttid;          // 900B
  u8 sendiddelay;    // 900C
  u8 mdfa;           // 900D display mode A
  u8 mdfb;           // 900E display mode B
  u8 mdfc;           // 900F display mode C
  u8 autolock;       // 9010
  u8 alarmmode;      // 9011
  u8 alarmsound;     // 9012
  u8 unknown13;               // 9013
  u8 ste;            // 9014 tail noise clear
  u8 rpste;          // 9015 repeater noise clear
  u8 rptrl;          // 9016 repeater noise detect
  u8 roger;          // 9017 sound at TX end
  u8 workband;       // 9018 current band A/B/C
  u8 fmradio;        // 9019 (0 = on, 1 = off)
  u8 u1a:2,                   // 901A
     workmodec:2,
     workmodeb:2,
     workmodea:2;
  u8 keylock;        // 901B
  u8 powermsg;       // 901C
  u8 btwrite;        // 901D
  u8 rtone;          // 901E
  u8 unknown1f;               // 901F
} settings1;

#seekto 0x9020;
struct {
  u8 voxdelay;       // 9020
  u8 menuexit;       // 9021
  u8 unknown02[2];            // 9022-9023
  u8 pwrondelay;     // 9024
  u8 wxch;           // 9025
  u8 dividech;       // 9026
  u8 scansave;       // 9027
  u8 voxsw;          // 9028
  u8 side1;          // 9029
  u8 side1l;         // 902A
  u8 side2;          // 902B
  u8 side2l;         // 902C
  u8 zonea;          // 902D
  u8 zoneb;          // 902E
  u8 zonec;          // 902F
  u8 unknown10[9];            // 9030-9038
  u8 abuvxfer;       // 9039
  u8 soundxfer;      // 903A
  u8 key0l;          // 903B-903F long press of keys 0-4
  u8 key1l;
  u8 key2l;
  u8 key3l;
  u8 key4l;
} settings2;

#seekto 0x9040;
struct {
  u8 key5l;          // 9040-9044 long press of keys 5-9
  u8 key6l;
  u8 key7l;
  u8 key8l;
  u8 key9l;
  u8 rxinterrupt;    // 9045
  u8 breathing;      // 9046
  u8 noaaalarm;      // 9047
  u8 radiobacklight; // 9048
  ul16 scanlow;               // 9049-904A VFO scan range, MHz
  ul16 scanhigh;              // 904B-904C
} settings3;

#seekto 0xA000;
struct {
  u8 curid[5];                // A000-A004
  u8 unknown05;
  u8 pttid;          // A006
  u8 ontime;         // A007
  u8 offtime;        // A008
} dtmf;

#seekto 0xA020;
struct {
  u8 code[6];
  u8 unused[10];
} dtmfcodes[22];

// FM/AM/SSB receiver (CPS GetModulationInfo_Parameter). Entry 0 of each
// band is the current frequency, entries 1-15 are channels. Frequencies
// are 0 or 0xFFFF when empty.
#seekto 0xB000;
struct {
  ul16 fmfreq[16];            // 00 10 kHz units
  u8 fmcurch;                 // 20
  u8 workmode;                // 21
  ul16 amfreq[16];            // 22 kHz
  u8 amcurch;                 // 42
  u8 modmode;                 // 43
  u8 amrxgain;                // 44
  struct {
    ul16 freq;                // kHz
    u8 bandwidth;
    il16 beat;                // Hz
  } ssb[16];                  // 45
  u8 ssbcurch;                // 95
  u8 ssbstep;                 // 96
  u8 amstep;                  // 97
  u8 ssbrxgain;               // 98
} modulation;

#seekto 0xC000;
struct {
  char name[12];
  u8 unused[4];
} zones[10];

// FM names 0-15, AM 16-31, SSB 32-47. Entry 0 of each band is unused.
#seekto 0xD000;
struct {
  char name[12];
  u8 unused[4];
} modnames[48];

// APRS block (radio address space "T"/"X" 0x00-0x7F), stored after the
// main memory. The CPS writes each option as a whole byte.
#seekto 0xD300;
struct {
  u8 aprsswitch;              // 00
  u8 gpsswitch;               // 01
  u8 latlonunit;              // 02
  u8 speedunit;               // 03
  u8 distanceunit;            // 04
  u8 altitudeunit;            // 05
  u8 timezone;                // 06
  u8 northsouth;              // 07 'N' or 'S'
  u8 latmin;                  // 08
  u8 latdeg;                  // 09
  u8 latsec;                  // 0A
  u8 eastwest;                // 0B 'W' or 'E'
  u8 lonmin;                  // 0C
  u8 londeg;                  // 0D
  u8 lonsec;                  // 0E
  ul16 altitude;              // 0F-10 signed
  u8 callsign[6];             // 11-16 ASCII, FF padded
  u8 ssid;                    // 17
  u8 routing;                 // 18
  u8 sitetype;                // 19
  u8 symbol;                  // 1A
  u8 usericon;                // 1B
  u8 workingch;               // 1C
  u8 priority;                // 1D
  u8 txdelay;                 // 1E
  u8 chmute;                  // 1F
  u8 prompttone;              // 20
  u8 autopopup;               // 21
  u8 beacontype;              // 22
  u8 unknown23;
  u8 beacontime;              // 24
  u8 unknown25;
  u8 micetype;                // 26
  u8 tnctype;                 // 27
  u8 fwdchannel;              // 28
  u8 fwdrouting;              // 29
  u8 fwdwait;                 // 2A
  u8 path1[6];                // 2B-30
  u8 path1ssid;               // 31
  u8 path2[6];                // 32-37
  u8 path2ssid;               // 38
  u8 unknown39[21];           // 39-4D
  u8 sendmsg;                 // 4E
  u8 message[40];             // 4F-76 GB2312, FF padded
  u8 txreport;                // 77
  u8 popuptime;               // 78
} aprs;
"""

CMD_ACK = b"\x06"

# Address ranges read and written by the OEM CPS (start, end-exclusive).
MEM_RANGES = [
    (0x0000, 0x7C00),   # 990 channels x 32 bytes, rounded up to a block
    (0x8000, 0x8080),   # VFO A/B/C
    (0x9000, 0x9080),   # function settings
    (0xA000, 0xA180),   # DTMF
    (0xB000, 0xB100),   # AM/SSB modulation channels
    (0xC000, 0xC100),   # zone names
    (0xD000, 0xD300),   # modulation channel names
]
RADIO_MEM_END = 0xD300

# The radio keeps APRS in a separate 128-byte address space, read with
# "T" and written with "X". The image stores it after the main memory,
# followed by 16 bytes once used for the radio's "F" response. They are
# now always left as 0xFF so images carry nothing that identifies the radio.
APRS_OFFSET = RADIO_MEM_END
APRS_SIZE = 0x80
IDENT_OFFSET = APRS_OFFSET + APRS_SIZE
IDENT_SIZE = 16
MEM_SIZE = IDENT_OFFSET + IDENT_SIZE

FHSS_FLAG_ACTIVE = 0xA0
FHSS_CODE_NULL = 0xFFFFFF

# DCS codes in the order used by the radio (index 1-105 normal,
# 106-210 inverted).
DTCS_CODES = tuple(sorted(chirp_common.DTCS_CODES + (645,)))

POWER_LEVELS = [
    chirp_common.PowerLevel("High", watts=8.00),
    chirp_common.PowerLevel("Middle", watts=4.00),
    chirp_common.PowerLevel("Low", watts=1.00),
]

PTTID_LIST = ["Off", "BOT", "EOT", "Both"]
SCODE_LIST = ["%i" % x for x in range(1, 16)]
SCRAMBLE_LIST = ["Off"] + ["Scramble %i" % x for x in range(1, 9)]
ENCRYPT_LIST = ["Off", "Encryption 1", "Encryption 2", "Encryption 3"]

# Option lists, in the order used by the OEM CPS.
OFF_ON = ["Off", "On"]
SQL_LIST = ["Off"] + ["Level %i" % x for x in range(1, 10)]
SAVE_LIST = ["Off", "Normal", "Super", "Deep"]
VOX_LIST = ["Level %i" % x for x in range(1, 10)]
ABR_LIST = ["Always On", "5 sec", "10 sec", "15 sec", "20 sec", "30 sec",
            "1 min", "2 min", "3 min"]
TOT_LIST = ["Off"] + ["%i sec" % x for x in range(30, 241, 30)]
LANGUAGE_LIST = ["English", "Chinese"]
DTMFST_LIST = ["Off", "DT-ST", "ANI-ST", "DT+ANI"]
SCANMODE_LIST = ["Time Operated", "Carrier Operated", "Search"]
SENDIDDELAY_LIST = ["0 ms", "100 ms", "200 ms", "400 ms", "600 ms",
                    "800 ms", "1000 ms"]
DISPLAY_LIST = ["Name", "Frequency", "Channel Number"]
AUTOLOCK_LIST = ["Off", "5 sec", "10 sec", "15 sec"]
ALARMMODE_LIST = ["On Site", "Send Sound", "Send Code"]
RPT_LIST = ["Off"] + ["%i ms" % x for x in range(100, 1001, 100)]
ROGER_LIST = ["Off", "Beep", "Tone 1200"]
FMRADIO_LIST = ["On", "Off"]
WORKMODE_LIST = ["VFO Mode", "Channel Mode"]
POWERMSG_LIST = ["Preset Icons", "Battery Voltage"]
RTONE_LIST = ["1000 Hz", "1450 Hz", "1750 Hz", "2100 Hz"]
VOXDELAY_LIST = ["%.1f sec" % (x / 10) for x in range(5, 21)]
MENUEXIT_LIST = ["%i sec" % x for x in range(5, 51, 5)] + ["60 sec"]
PWRONDELAY_LIST = ["%.1f sec" % (x / 10) for x in range(2, 31, 2)]
DIVIDECH_LIST = ["Zone Channel Mode", "All Channel Mode"]
SCANSAVE_LIST = ["All", "RX", "TX"]
SIDEKEY_LIST = ["Radio", "Monitor", "Scan", "Search", "SOS", "Spectrum",
                "Beacon TX", "PTT C"]
ZONE_COUNT = 10
ZONE_SIZE = 99
ZONE_LIST = ["Zone %i" % x for x in range(1, ZONE_COUNT + 1)]
KEY_LIST = ["None", "Radio", "VOX", "Search", "Spectrum", "NOAA",
            "Scan QT", "Squelch", "Freq Step", "TX Power", "CH Memory",
            "Zone Select", "Standby Set", "CTCSS/DCS", "Freq Offset",
            "Freq Dir", "RX Modulation", "Tone TX", "Transfer",
            "GPS Switch", "APRS Switch", "Roger", "BT Write Freq"]
DTMF_PTTID_LIST = ["Off", "BOT", "EOT", "Both"]
DTMF_TIME_LIST = ["50 ms", "100 ms", "200 ms", "300 ms", "500 ms"]
DTMF_CHARS = "0123456789ABCD*#"
# The radio stores 22 code groups, but channels can only select 1-15 and
# the CPS shows only those. Groups 16-22 are kept unchanged.
DTMF_GROUPS_SHOWN = 15

VFO_SFTD_LIST = ["None", "+", "-"]
VFO_STEP_LIST = ["2.5 kHz", "5.0 kHz", "6.25 kHz", "8.33 kHz", "10.0 kHz",
                 "12.5 kHz", "20.0 kHz", "25.0 kHz", "50.0 kHz",
                 "100.0 kHz"]
VFO_MOD_LIST = ["FM", "AM"]
TONE_LIST = (["Off"] + ["%.1f Hz" % t for t in chirp_common.TONES] +
             ["D%03iN" % c for c in DTCS_CODES] +
             ["D%03iI" % c for c in DTCS_CODES])

# (group, object path, field, label, options, doc)
LIST_SETTINGS = [
    ("basic", "settings1", "sql", "Squelch Level", SQL_LIST,
     "Squelch level"),
    ("basic", "settings1", "save", "Battery Save", SAVE_LIST,
     "Battery saver mode"),
    ("basic", "settings1", "tot", "Timeout Timer", TOT_LIST,
     "Maximum transmit time"),
    ("basic", "settings1", "tdr", "Dual Watch", OFF_ON,
     "Dual watch / dual receive"),
    ("basic", "settings1", "beep", "Beep", OFF_ON, "Key beep"),
    ("basic", "settings1", "voice", "Voice Prompt", OFF_ON,
     "Voice prompts"),
    ("basic", "settings1", "language", "Language", LANGUAGE_LIST,
     "Menu language (the radio's menus change to this language)"),
    ("basic", "settings1", "scanmode", "Scan Resume", SCANMODE_LIST,
     "How scanning resumes after stopping on a signal"),
    ("basic", "settings1", "autolock", "Auto Key Lock", AUTOLOCK_LIST,
     "Lock the keypad after a period of inactivity"),
    ("basic", "settings1", "keylock", "Keypad Lock", OFF_ON,
     "Keypad lock"),
    ("basic", "settings1", "ste", "Tail Noise Clear", OFF_ON,
     "Squelch tail elimination"),
    ("basic", "settings1", "rpste", "Repeater Tail Clear", RPT_LIST,
     "Repeater squelch tail elimination"),
    ("basic", "settings1", "rptrl", "Repeater Tail Detect", RPT_LIST,
     "Repeater squelch tail detection delay"),
    ("basic", "settings1", "roger", "End of TX Sound", ROGER_LIST,
     "Sound sent at the end of a transmission"),
    ("basic", "settings1", "rtone", "Tone Burst", RTONE_LIST,
     "Repeater access tone burst frequency"),
    ("basic", "settings1", "fmradio", "FM Radio", FMRADIO_LIST,
     "Enable the broadcast FM radio"),
    ("basic", "settings1", "alarmmode", "Alarm Mode", ALARMMODE_LIST,
     "What the SOS alarm does"),
    ("basic", "settings1", "alarmsound", "Alarm Sound", OFF_ON,
     "Play the alarm sound locally"),
    ("basic", "settings1", "btwrite", "Bluetooth Programming", OFF_ON,
     "Allow programming over Bluetooth. With this off, use the cable."),
    ("basic", "settings2", "menuexit", "Menu Exit Time", MENUEXIT_LIST,
     "Time before the menu closes automatically"),
    ("basic", "settings2", "pwrondelay", "Power On Delay", PWRONDELAY_LIST,
     "Delay at power on"),
    ("basic", "settings2", "scansave", "Tone Scan Save", SCANSAVE_LIST,
     "Which tone a CTCSS/DCS scan result is saved to"),
    ("basic", "settings2", "abuvxfer", "A/B U/V Transfer", OFF_ON,
     "A/B U/V transfer"),
    ("basic", "settings2", "soundxfer", "Sound Transfer", OFF_ON,
     "Sound transfer"),
    ("basic", "settings3", "rxinterrupt", "Radio RX Interruption", OFF_ON,
     "Interrupt the FM radio when a signal is received"),
    ("basic", "settings3", "noaaalarm", "NOAA Alarm", OFF_ON,
     "NOAA weather alert"),

    ("vox", "settings2", "voxsw", "VOX", OFF_ON, "Voice operated transmit"),
    ("vox", "settings1", "vox", "VOX Level", VOX_LIST, "VOX sensitivity"),
    ("vox", "settings2", "voxdelay", "VOX Delay", VOXDELAY_LIST,
     "Time VOX stays keyed after speech stops"),

    ("display", "settings1", "abr", "Backlight Timeout", ABR_LIST,
     "Time before the backlight turns off"),
    ("display", "settings3", "radiobacklight", "Radio Backlight", OFF_ON,
     "Backlight while listening to the FM radio"),
    ("display", "settings3", "breathing", "Breathing Light", OFF_ON,
     "Breathing indicator light"),
    ("display", "settings1", "powermsg", "Power On Display", POWERMSG_LIST,
     "What is shown at power on"),
    ("display", "settings1", "mdfa", "Display Mode A", DISPLAY_LIST,
     "Channel display for band A"),
    ("display", "settings1", "mdfb", "Display Mode B", DISPLAY_LIST,
     "Channel display for band B"),
    ("display", "settings1", "mdfc", "Display Mode C", DISPLAY_LIST,
     "Channel display for band C"),

    ("work", "settings1", "workmodea", "Work Mode A", WORKMODE_LIST,
     "VFO or channel mode for band A"),
    ("work", "settings1", "workmodeb", "Work Mode B", WORKMODE_LIST,
     "VFO or channel mode for band B"),
    ("work", "settings1", "workmodec", "Work Mode C", WORKMODE_LIST,
     "VFO or channel mode for band C"),
    ("work", "settings2", "dividech", "Channel List", DIVIDECH_LIST,
     "Browse channels by zone or all together"),
    ("work", "settings2", "zonea", "Zone A", ZONE_LIST,
     "Current zone for band A"),
    ("work", "settings2", "zoneb", "Zone B", ZONE_LIST,
     "Current zone for band B"),
    ("work", "settings2", "zonec", "Zone C", ZONE_LIST,
     "Current zone for band C"),

    ("keys", "settings2", "side1", "Side Key 1 Short", SIDEKEY_LIST,
     "Side key 1 short press function"),
    ("keys", "settings2", "side1l", "Side Key 1 Long", SIDEKEY_LIST,
     "Side key 1 long press function"),
    ("keys", "settings2", "side2", "Side Key 2 Short", SIDEKEY_LIST[:7],
     "Side key 2 short press function"),
    ("keys", "settings2", "side2l", "Side Key 2 Long", SIDEKEY_LIST[:7],
     "Side key 2 long press function"),
] + [
    ("keys", "settings2" if k < 5 else "settings3", "key%il" % k,
     "Key %i Long" % k, KEY_LIST, "Number key %i long press function" % k)
    for k in range(10)
] + [
    ("dtmf", "settings1", "dtmfst", "DTMF Sidetone", DTMFST_LIST,
     "Which DTMF codes are heard locally"),
    ("dtmf", "settings1", "pttid", "PTT ID (Function)", PTTID_LIST,
     "When to send the PTT ID code (Function settings, 0x900B)"),
    ("dtmf", "dtmf", "pttid", "PTT ID (DTMF)", DTMF_PTTID_LIST,
     "When to send the PTT ID code (DTMF settings, 0xA006)"),
    ("dtmf", "settings1", "sendiddelay", "PTT ID Delay", SENDIDDELAY_LIST,
     "Delay before sending the PTT ID"),
    ("dtmf", "dtmf", "ontime", "DTMF On Time", DTMF_TIME_LIST,
     "DTMF digit duration"),
    ("dtmf", "dtmf", "offtime", "DTMF Off Time", DTMF_TIME_LIST,
     "DTMF inter-digit gap"),
]


def _unique(items):
    """Make list labels unique (CHIRP selects list values by label)."""
    out = []
    for item in items:
        label, n = item, 2
        while label in out:
            label = "%s (%i)" % (item, n)
            n += 1
        out.append(label)
    return out


# APRS option lists, from the OEM CPS (English resources).
APRS_SSID_LIST = [str(i) for i in range(16)]
APRS_ICON_LIST = _unique([
    "Police", "[/\\\"]", "Digi", "Phone", "DX Cluster", "HF Gateway",
    "S-Aircraft", "Mobile Satellite", "Wheelchair", "Snowmobile",
    "Red Cross", "Boy Scouts", "House QTH(VHF)", "X", "Red Dot", "[/0]",
    "[/1]", "[/2]", "[/3]", "[/4]", "[/5]", "[/6]", "[/7]", "[/8]", "[/9]",
    "Fire", "Campground", "Motorcycle", "Railroad", "File Server",
    "HC Future", "Aid Station", "BBS", "Canoe", "[/D]", "Eyeball",
    "Farm Vehicle", "Grid Square", "Hotel", "TCP/IP", "[/J]", "School",
    "PC user", "MacAPRS", "NTS Station", "Balloon", "Police", "[/Q]",
    "REC.Vehicle", "Space Shuttle", "SSTV", "Bus", "ATV", "NWS Site",
    "Helicopter", "Yacht", "WinAPRS", "Triangle", "MAIL", "Aircraft",
    "WX Station", "Dish Antenna", "Ambulance", "Command Post", "Fire dept",
    "Horse", "Fire Truck", "Glider", "Hospital", "IOTA", "Jeep", "Truck",
    "Laptop", "Node", "EOC", "Rover", "[/q]", "Repeater", "Ship",
    "Truck Stop", "Truck(18Wheel)", "Van", "Water Station", "X-APRS(Unix)",
    "Yagi@QTH", "[/z]", "[/{]", "[/I]", "[/}]", "[/~]"])

# (field, label, options, mask, doc)
APRS_LIST_SETTINGS = [
    ("aprsswitch", "APRS", OFF_ON, 0x0F, "Turn APRS on or off"),
    ("gpsswitch", "GPS", OFF_ON, 0x0F, "Turn the GPS receiver on or off"),
    ("sitetype", "Position Source",
     ["Fixed Coordinates", "GPS Coordinates"], 0x0F,
     "Send the fixed position below or the GPS position"),
    ("ssid", "SSID", APRS_SSID_LIST, 0x0F, "APRS SSID for this station"),
    ("routing", "Routing", ["OFF", "WIDE1-1", "WIDE1-1,WIDE2-1", "PATH1",
                            "PATH1,PATH2"], 0x0F,
     "Digipeater path for transmitted packets"),
    ("path1ssid", "Path 1 SSID", APRS_SSID_LIST, 0x0F,
     "SSID for custom path 1"),
    ("path2ssid", "Path 2 SSID", APRS_SSID_LIST, 0x0F,
     "SSID for custom path 2"),
    ("symbol", "Station Symbol",
     ["[/[] Pedestrian", "[/b] Bicycle", "[/>] Car",
      "[/R] Recreational Vehicle", "User Defined"], 0x0F,
     "APRS map symbol"),
    ("usericon", "User Defined Symbol", APRS_ICON_LIST, 0x7F,
     "Symbol used when Station Symbol is User Defined"),
    ("workingch", "APRS Channel", ["CH/VFO A", "CH/VFO B", "CH/VFO C"],
     0x0F, "Band used for APRS"),
    ("priority", "APRS Priority", ["Call", "APRS"], 0x0F,
     "Whether voice or APRS has priority"),
    ("txdelay", "Data TX Delay",
     ["100 ms", "150 ms", "200 ms", "250 ms", "300 ms", "400 ms", "500 ms",
      "750 ms", "1000 ms"], 0x0F, "Delay before APRS data is sent"),
    ("chmute", "APRS Channel Mute", OFF_ON, 0x0F,
     "Mute audio on the APRS channel"),
    ("prompttone", "Decode Prompt Tone", OFF_ON, 0x0F,
     "Beep when an APRS packet is decoded"),
    ("autopopup", "RX Auto Pop-up", OFF_ON, 0x0F,
     "Show received packets automatically"),
    ("popuptime", "Beacon Pop-up Time",
     ["5 sec", "10 sec", "20 sec", "30 sec", "60 sec", "Manual"], 0x0F,
     "How long a received beacon is shown"),
    ("beacontype", "Beacon TX Type", ["Manual", "Timed"], 0x0F,
     "Send beacons manually or on a timer"),
    ("beacontime", "Timed Beacon Interval",
     ["30 sec", "1 min", "2 min", "3 min", "5 min", "10 min", "15 min",
      "20 min", "30 min", "60 min"], 0x0F, "Interval for timed beacons"),
    ("micetype", "Mic-E Status",
     ["Off Duty", "Enroute", "In Service", "Returning", "Committed",
      "Special", "Priority", "Emergency"], 0x0F,
     "Mic-E position comment"),
    ("txreport", "TX Data Reporting", OFF_ON, 0x0F,
     "Report position data when transmitting"),
    ("sendmsg", "Send Custom Message", OFF_ON, 0x0F,
     "Include the custom message in beacons"),
    ("tnctype", "TNC Data Type", ["OFF", "KISS"], 0x0F,
     "KISS TNC output"),
    ("fwdchannel", "Forward Channel", ["CH A", "CH B", "CH A + CH B"],
     0x0F, "Channel used when forwarding (digipeating)"),
    ("fwdrouting", "Forward Routing", ["OFF", "WIDE1", "WIDE1,WIDE2",
                                       "PATH1", "PATH1,PATH2"], 0x0F,
     "Aliases this radio digipeats"),
    ("fwdwait", "Forward Wait", ["%i sec" % i for i in range(10)], 0x0F,
     "Delay before forwarding"),
    ("latlonunit", "Position Format",
     ["Degree", "Degree Minute", "Degree Minute Second"], 0x0F,
     "How positions are displayed"),
    ("speedunit", "Speed Unit", ["km/h", "knots", "mph"], 0x0F,
     "Speed unit"),
    ("distanceunit", "Distance Unit", ["Kilometer", "Nautical Mile", "Mile"],
     0x0F, "Distance unit"),
    ("altitudeunit", "Altitude Unit", ["Meter", "Foot"], 0x0F,
     "Altitude unit"),
    ("timezone", "Time Zone", ["UTC%+i" % i for i in range(-12, 15)], 0x1F,
     "Local time zone"),
]

# (field, label, maximum)
APRS_POSITION = [
    ("latdeg", "Latitude Degrees", 90),
    ("latmin", "Latitude Minutes", 59),
    ("latsec", "Latitude Seconds", 59),
    ("londeg", "Longitude Degrees", 180),
    ("lonmin", "Longitude Minutes", 59),
    ("lonsec", "Longitude Seconds", 59),
]

APRS_CALL_CHARS = "ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789"

MOD_WORKMODE_LIST = ["VFO Mode", "CH Mode"]
MOD_MODE_LIST = ["FM", "AM", "LSB", "USB", "CW"]
MOD_RXGAIN_LIST = ["AGC"] + ["%i dB" % -x for x in range(36)]
AM_STEP_LIST = ["1 kHz", "5 kHz", "10 kHz", "100 kHz"]
SSB_STEP_LIST = ["1 kHz", "5 kHz", "10 kHz", "100 kHz", "500 kHz",
                 "1000 kHz"]
SSB_BW_LIST = ["0.5 kHz", "1.0 kHz", "1.2 kHz", "2.2 kHz", "3.0 kHz",
               "4.0 kHz"]
SSB_BW_DEFAULT = 4
SSB_BEAT_RANGE = (-32760, 27240)
# Band: (CPS ranges in stored units, default for the current frequency,
#        name table base, units label)
MOD_BANDS = {
    "fm": ([(6400, 10800)], 6400, 0, "MHz"),
    "am": ([(153, 279), (520, 1710), (2300, 26100)], 153, 16, "kHz"),
    "ssb": ([(150, 30000)], 150, 32, "kHz"),
}
MOD_CHANNELS = 16

SETTING_GROUPS = [
    ("basic", "Basic Settings"),
    ("vox", "VOX"),
    ("display", "Display"),
    ("work", "Work Mode"),
    ("keys", "Key Assignments"),
    ("dtmf", "DTMF"),
]


def _send(radio, data):
    radio.pipe.write(data)


def _recv(radio, length):
    data = radio.pipe.read(length)
    if len(data) != length:
        LOG.debug("Wanted %i bytes, got %i: %s", length, len(data),
                  util.hexprint(data))
        raise errors.RadioError("Radio did not respond as expected "
                                "(wanted %i bytes, got %i)" %
                                (length, len(data)))
    return data


def _enter_programming_mode(radio):
    radio.pipe.timeout = 1
    _send(radio, radio._magic)
    ack = radio.pipe.read(1)
    if ack != CMD_ACK:
        if ack:
            raise errors.RadioError("Radio refused programming mode")
        raise errors.RadioNoResponse()

    _send(radio, b"F")
    # The F reply is not decoded and may identify the individual radio,
    # so it is neither logged nor kept.
    ident = _recv(radio, IDENT_SIZE)
    LOG.debug("F response: %i bytes", len(ident))

    _send(radio, b"M")
    model = _recv(radio, 12)
    LOG.debug("M response:\n%s", util.hexprint(model))
    model_str = model.replace(b"\x00", b"").strip()
    if model_str != radio._model_code:
        raise errors.RadioError("Radio reports unsupported model %r" %
                                model_str)

    _send(radio, radio._cryptsetup)
    if radio.pipe.read(1) != CMD_ACK:
        raise errors.RadioError("Radio did not accept encryption setup")


def _exit_programming_mode(radio):
    try:
        _send(radio, b"E")
    except Exception:
        LOG.exception("Failed to send exit command")


# The CPS tries each block up to 3 times.
BLOCK_TRIES = 3


def _drain(radio):
    """Discard any partial reply left over from a failed attempt."""
    try:
        if hasattr(radio.pipe, "reset_input_buffer"):
            radio.pipe.reset_input_buffer()
            return
        # A short read has already waited out the timeout and emptied
        # the buffer. Bounded so a noisy adapter can't hang the clone.
        for _ in range(8):
            if len(radio.pipe.read(64)) < 64:
                break
    except Exception:
        pass


def _read_block(radio, addr, size, cmd=b"R"):
    cmd = struct.pack(">cHB", cmd, addr, size)
    for attempt in range(BLOCK_TRIES):
        try:
            _send(radio, cmd)
            resp = _recv(radio, 4 + size)
            if resp[:4] == cmd:
                return baofeng_uv17Pro._crypt(radio._encrsym, resp[4:])
            LOG.debug("Bad header for block %04x: %s", addr,
                      util.hexprint(resp[:4]))
        except errors.RadioError as e:
            LOG.debug("Reading block %04x failed: %s", addr, e)
        if attempt + 1 < BLOCK_TRIES:
            LOG.warning("Retrying block 0x%04x (attempt %i)",
                        addr, attempt + 2)
            _drain(radio)
    raise errors.RadioError("Bad response reading block 0x%04x" % addr)


def _write_block(radio, addr, size, cmd=b"W", offset=None):
    if offset is None:
        offset = addr
    data = radio.get_mmap()[offset:offset + size]
    data = baofeng_uv17Pro._crypt(radio._encrsym, data)
    frame = struct.pack(">cHB", cmd, addr, size) + data
    for attempt in range(BLOCK_TRIES):
        _send(radio, frame)
        if radio.pipe.read(1) == CMD_ACK:
            return
        if attempt + 1 < BLOCK_TRIES:
            LOG.warning("Retrying block %s 0x%04x (attempt %i)",
                        cmd.decode(), addr, attempt + 2)
            _drain(radio)
    raise errors.RadioError("Radio did not ack block %s 0x%04x" %
                            (cmd.decode(), addr))


def _total_blocks(radio):
    return sum((end - start) // radio.BLOCK_SIZE
               for start, end in radio._ranges)


def do_download(radio):
    _enter_programming_mode(radio)

    data = bytearray(b"\xFF" * radio._memsize)
    status = chirp_common.Status()
    status.msg = "Cloning from radio"
    status.max = _total_blocks(radio) + 1
    status.cur = 0

    for start, end in radio._ranges:
        for addr in range(start, end, radio.BLOCK_SIZE):
            radio.pipe.log("Reading block %04x" % addr)
            data[addr:addr + radio.BLOCK_SIZE] = _read_block(
                radio, addr, radio.BLOCK_SIZE)
            status.cur += 1
            radio.status_fn(status)

    radio.pipe.log("Reading APRS block")
    data[APRS_OFFSET:APRS_OFFSET + APRS_SIZE] = _read_block(
        radio, 0, APRS_SIZE, b"T")
    status.cur += 1
    radio.status_fn(status)

    return memmap.MemoryMapBytes(bytes(data))


def do_upload(radio):
    _enter_programming_mode(radio)

    status = chirp_common.Status()
    status.msg = "Cloning to radio"
    status.max = _total_blocks(radio) + int(radio._has_aprs)
    status.cur = 0

    for start, end in radio._ranges:
        for addr in range(start, end, radio.BLOCK_SIZE):
            radio.pipe.log("Writing block %04x" % addr)
            _write_block(radio, addr, radio.BLOCK_SIZE)
            status.cur += 1
            radio.status_fn(status)

    if radio._has_aprs:
        radio.pipe.log("Writing APRS block")
        _write_block(radio, 0, APRS_SIZE, b"X", APRS_OFFSET)
        status.cur += 1
        radio.status_fn(status)
    else:
        LOG.info("Image has no APRS data; leaving the radio's APRS alone")


def _decode_tone(val):
    if val in (0x0000, 0xFFFF):
        return "", None, None
    if val & 0xFF00:
        # As the CPS: a low byte of 00 or FF means no tone. Anything
        # outside CHIRP's tone list is treated as no tone too.
        tone = val / 10.0
        if (val & 0xFF) not in (0x00, 0xFF) and tone in chirp_common.TONES:
            return "Tone", tone, None
        LOG.warning("Unknown tone value 0x%04x", val)
        return "", None, None
    index = val & 0xFF
    if 1 <= index <= len(DTCS_CODES):
        return "DTCS", DTCS_CODES[index - 1], "N"
    if len(DTCS_CODES) < index <= 2 * len(DTCS_CODES):
        return "DTCS", DTCS_CODES[index - len(DTCS_CODES) - 1], "R"
    LOG.warning("Unknown tone value 0x%04x", val)
    return "", None, None


def _encode_tone(mode, value, pol):
    if mode == "Tone":
        return int(round(value * 10))
    if mode == "DTCS":
        index = DTCS_CODES.index(value) + 1
        if pol == "R":
            index += len(DTCS_CODES)
        return index
    return 0


@directory.register
class RT950Pro(chirp_common.CloneModeRadio):
    """Radtel RT-950 Pro"""
    VENDOR = "Radtel"
    MODEL = "RT-950 Pro"
    BAUD_RATE = 115200
    BLOCK_SIZE = 0x80

    _magic = b"PROGRAMBT9000U"
    _model_code = b"RT-950"
    # Fixed "SEND" frame. Byte 4 (0x21) selects offset 4, whose value
    # (0x01) selects XOR key index 1 ("CO 7") -- same as the UV-17Pro.
    _cryptsetup = (b"SEND\x21\x05\x0D\x01\x01\x01\x04\x11\x08\x05"
                   b"\x0D\x0D\x01\x11\x0F\x09\x12\x09\x10\x04\x00")
    _encrsym = 1

    _ranges = MEM_RANGES
    _memsize = MEM_SIZE
    _has_aprs = False
    _upper = 990

    # TX allowed bands per the OEM CPS; RX covers 18-1000 MHz.
    VALID_BANDS = [(18000000, 1000000000)]
    _TX_BANDS = [(136000000, 174000000), (200000000, 260000000),
                 (350000000, 470000000)]

    _valid_chars = chirp_common.CHARSET_ASCII

    @classmethod
    def get_prompts(cls):
        rp = chirp_common.RadioPrompts()
        rp.experimental = (
            "This driver was built by analysing the OEM programming "
            "software and has had limited testing with a real radio. "
            "Save a backup image of your radio before uploading.")
        rp.pre_download = (
            "1. Turn the radio off.\n"
            "2. Connect the programming cable.\n"
            "3. Turn the radio on.\n"
            "4. Click OK to download from the radio.\n")
        rp.pre_upload = (
            "1. Turn the radio off.\n"
            "2. Connect the programming cable.\n"
            "3. Turn the radio on.\n"
            "4. Click OK to upload to the radio.\n")
        return rp

    def get_features(self):
        rf = chirp_common.RadioFeatures()
        rf.has_settings = True
        rf.has_bank = False
        rf.has_ctone = True
        rf.has_cross = True
        rf.has_rx_dtcs = True
        rf.has_tuning_step = False
        rf.has_name = True
        rf.can_odd_split = True
        rf.valid_name_length = 12
        rf.valid_characters = self._valid_chars
        rf.valid_skips = ["", "S"]
        rf.valid_tmodes = ["", "Tone", "TSQL", "DTCS", "Cross"]
        rf.valid_cross_modes = ["Tone->Tone", "Tone->DTCS", "DTCS->Tone",
                                "->Tone", "->DTCS", "DTCS->", "DTCS->DTCS"]
        rf.valid_power_levels = POWER_LEVELS
        rf.valid_duplexes = ["", "-", "+", "split", "off"]
        rf.valid_modes = ["FM", "NFM", "AM", "NAM"]
        rf.valid_dtcs_codes = DTCS_CODES
        rf.valid_tuning_steps = [2.5, 5.0, 6.25, 8.33, 10.0, 12.5, 20.0,
                                 25.0, 50.0, 100.0]
        rf.valid_bands = self.VALID_BANDS
        rf.memory_bounds = (1, self._upper)
        rf.has_sub_devices = self._zone_mode()
        return rf

    def _zone_mode(self):
        """True when the radio's Zone/All Channel setting is Zone mode.

        The CPS reads the byte as ``& 0x0F % 2``: even values select Zone
        Channel Mode. Without an image there is nothing to read, so the
        radio is shown as one list.
        """
        memobj = getattr(self, "_memobj", None)
        if memobj is None:
            return False
        return int(memobj.settings2.dividech) % 2 == 0

    def get_sub_devices(self):
        """Return the 10 zones, each a 99-channel view of this radio."""
        zones = []
        for i in range(ZONE_COUNT):
            name = self._text(self._memobj.zones[i].name.get_raw()).strip()
            variant = "Zone %i" % (i + 1)
            if name:
                variant += " %s" % name
            cls = type("RT950ProZone%i" % (i + 1), (RT950ProZone,),
                       {"VARIANT": variant})
            zones.append(cls(self, i))
        return zones

    def sync_in(self):
        try:
            self._mmap = do_download(self)
        except errors.RadioError:
            raise
        except Exception:
            LOG.exception("Unexpected error during download")
            raise errors.RadioError("Unexpected error communicating "
                                    "with the radio")
        finally:
            _exit_programming_mode(self)
        self.process_mmap()

    def sync_out(self):
        try:
            do_upload(self)
        except errors.RadioError:
            raise
        except Exception:
            LOG.exception("Unexpected error during upload")
            raise errors.RadioError("Unexpected error communicating "
                                    "with the radio")
        finally:
            _exit_programming_mode(self)

    def process_mmap(self):
        # Images saved before APRS support end at RADIO_MEM_END. Pad
        # them, and never upload APRS from them.
        size = len(self._mmap.get_packed())
        self._has_aprs = size >= MEM_SIZE
        if size < MEM_SIZE:
            self._mmap = memmap.MemoryMapBytes(
                self._mmap.get_packed() + b"\xFF" * (MEM_SIZE - size))
        self._memobj = bitwise.parse(MEM_FORMAT, self._mmap)

    def save_mmap(self, filename):
        # An image without APRS data must stay that way when saved, or
        # reopening it would upload the blank APRS padding to the radio.
        if self._has_aprs:
            return super().save_mmap(filename)
        full = self._mmap
        self._mmap = memmap.MemoryMapBytes(
            full.get_packed()[:RADIO_MEM_END])
        try:
            return super().save_mmap(filename)
        finally:
            self._mmap = full

    def get_raw_memory(self, number):
        return repr(self._memobj.memory[number - 1])

    @staticmethod
    def _is_empty(_mem):
        raw = _mem.get_raw()[:4]
        return raw in (b"\xFF" * 4, b"\x00" * 4)

    def get_memory(self, number):
        _mem = self._memobj.memory[number - 1]
        mem = chirp_common.Memory()
        mem.number = number

        if self._is_empty(_mem):
            mem.empty = True
            return mem

        mem.freq = int(_mem.rxfreq) * 10

        if _mem.txfreq.get_raw() in (b"\xFF" * 4, b"\x00" * 4):
            mem.duplex = "off"
            mem.offset = 0
        else:
            txfreq = int(_mem.txfreq) * 10
            if txfreq == mem.freq:
                mem.duplex = ""
            elif abs(txfreq - mem.freq) > 70000000:
                mem.duplex = "split"
                mem.offset = txfreq
            elif txfreq < mem.freq:
                mem.duplex = "-"
                mem.offset = mem.freq - txfreq
            else:
                mem.duplex = "+"
                mem.offset = txfreq - mem.freq

        mem.name = self._text(_mem.name.get_raw())

        txtone = _decode_tone(int(_mem.txtone))
        rxtone = _decode_tone(int(_mem.rxtone))
        chirp_common.split_tone_decode(mem, txtone, rxtone)

        if _mem.am:
            mem.mode = "NAM" if _mem.narrow else "AM"
        elif _mem.narrow:
            mem.mode = "NFM"
        else:
            mem.mode = "FM"

        # Out-of-range values are read modulo the list, as the CPS does.
        mem.power = POWER_LEVELS[int(_mem.txpower) % len(POWER_LEVELS)]
        mem.skip = "" if _mem.scan else "S"

        mem.extra = RadioSettingGroup("Extra", "extra")

        rs = RadioSetting("pttid", "PTT ID",
                          RadioSettingValueList(
                              PTTID_LIST,
                              current_index=int(_mem.pttid) % len(PTTID_LIST)))
        rs.set_doc("When to send the PTT ID code")
        mem.extra.append(rs)

        rs = RadioSetting("scode", "Signalling Group",
                          RadioSettingValueList(
                              SCODE_LIST,
                              current_index=int(_mem.scode) % len(SCODE_LIST)))
        rs.set_doc("DTMF signalling code group used for PTT ID")
        mem.extra.append(rs)

        rs = RadioSetting("bcl", "Busy Channel Lockout",
                          RadioSettingValueBoolean(bool(_mem.bcl)))
        rs.set_doc("Prevent transmitting while the channel is busy")
        mem.extra.append(rs)

        rs = RadioSetting("scramble", "Scrambler",
                          RadioSettingValueList(
                              SCRAMBLE_LIST,
                              current_index=(int(_mem.scramble) %
                                             len(SCRAMBLE_LIST))))
        rs.set_doc("Voice scrambler. Not permitted on amateur bands.")
        mem.extra.append(rs)

        rs = RadioSetting("encrypt", "Encryption",
                          RadioSettingValueList(
                              ENCRYPT_LIST,
                              current_index=int(_mem.encrypt)))
        rs.set_doc("Voice encryption. Not permitted on amateur bands.")
        mem.extra.append(rs)

        rs = RadioSetting("learning", "FHSS Learning",
                          RadioSettingValueBoolean(bool(_mem.learning)))
        rs.set_doc("Frequency hopping code learning")
        mem.extra.append(rs)

        code = int(_mem.fhss_code)
        if _mem.fhss_flag == FHSS_FLAG_ACTIVE:
            code_str = "%06X" % (code & 0x7FFFFF)
        else:
            code_str = ""
        rs = RadioSetting("fhss_code", "FHSS Code",
                          RadioSettingValueString(0, 6, code_str,
                                                  autopad=False,
                                                  charset="0123456789ABCDEF"
                                                          "abcdef"))
        rs.set_doc("Frequency hopping code, 6 hex digits "
                   "(000000-7FFFFF), blank for none")
        mem.extra.append(rs)

        return mem

    def set_memory(self, mem):
        _mem = self._memobj.memory[mem.number - 1]

        if mem.empty:
            _mem.set_raw(b"\xFF" * 32)
            return

        if self._is_empty(_mem):
            # Fresh channel: start from the CPS defaults
            _mem.set_raw(b"\xFF" * 16 + b"\xFF\xFF\xFF\xFF" + b"\xFF" * 12)
            _mem.unknown0 = 0
            _mem.scode = 0
            _mem.unknown1 = 0
            _mem.pttid = 0
            _mem.scramble = 0
            _mem.txpower = 0
            _mem.learning = 0
            _mem.narrow = 0
            _mem.encrypt = 0
            _mem.bcl = 0
            _mem.scan = 1
            _mem.unknown2 = 0
            _mem.am = 0

        _mem.rxfreq = mem.freq // 10

        if mem.duplex == "off":
            _mem.txfreq.fill_raw(b"\xFF")
        elif mem.duplex == "split":
            _mem.txfreq = mem.offset // 10
        elif mem.duplex == "+":
            _mem.txfreq = (mem.freq + mem.offset) // 10
        elif mem.duplex == "-":
            _mem.txfreq = (mem.freq - mem.offset) // 10
        else:
            _mem.txfreq = mem.freq // 10

        name = mem.name.rstrip()[:12].encode("ascii", "replace")
        _mem.name.set_raw(name.ljust(12, b"\xFF"))

        txtone, rxtone = chirp_common.split_tone_encode(mem)
        _mem.txtone = _encode_tone(*txtone)
        _mem.rxtone = _encode_tone(*rxtone)

        _mem.am = 1 if mem.mode in ("AM", "NAM") else 0
        _mem.narrow = 1 if mem.mode in ("NFM", "NAM") else 0

        if mem.power in POWER_LEVELS:
            _mem.txpower = POWER_LEVELS.index(mem.power)
        else:
            _mem.txpower = 0

        _mem.scan = 0 if mem.skip == "S" else 1

        for setting in mem.extra:
            name = setting.get_name()
            if name == "fhss_code":
                code = str(setting.value).strip()
                if code:
                    _mem.fhss_code = int(code, 16) & 0x7FFFFF
                    _mem.fhss_flag = FHSS_FLAG_ACTIVE
                else:
                    _mem.fhss_code = FHSS_CODE_NULL
                    _mem.fhss_flag = 0xFF
            elif name in ("bcl", "learning"):
                setattr(_mem, name, int(bool(setting.value)))
            else:
                setattr(_mem, name, int(setting.value))

    def validate_memory(self, mem):
        msgs = super().validate_memory(mem)
        if mem.empty:
            return msgs

        if mem.duplex != "off":
            if mem.duplex == "split":
                txfreq = mem.offset
            elif mem.duplex == "+":
                txfreq = mem.freq + mem.offset
            elif mem.duplex == "-":
                txfreq = mem.freq - mem.offset
            else:
                txfreq = mem.freq
            # CHIRP's own check rejects TX outside VALID_BANDS, which keeps
            # it inside the radio's 8-digit frequency field.
            if not any(lo <= txfreq <= hi for lo, hi in self._TX_BANDS):
                msgs.append(chirp_common.ValidationWarning(
                    "TX frequency %s is outside the radio's transmit "
                    "bands; the radio will not transmit on this channel" %
                    chirp_common.format_freq(txfreq)))

        for setting in mem.extra or []:
            if setting.get_name() == "fhss_code":
                code = str(setting.value).strip()
                if code:
                    try:
                        if not 0 <= int(code, 16) <= 0x7FFFFF:
                            raise ValueError()
                    except ValueError:
                        msgs.append(chirp_common.ValidationError(
                            "FHSS code must be 000000-7FFFFF"))
        return msgs

    # ---- Settings ---------------------------------------------------

    @staticmethod
    def _text(raw):
        """Printable ASCII from a name field; other bytes are dropped.

        Uninitialised or corrupt names would otherwise stop the settings
        page from loading.
        """
        data = bytes(raw)
        for stop in (b"\x00", b"\xFF"):
            data = data.split(stop)[0]
        text = data.decode("ascii", "ignore")
        return "".join(c for c in text
                       if c in chirp_common.CHARSET_ASCII).rstrip()

    @staticmethod
    def _digits_to_str(raw, chars, length):
        out = ""
        for b in [int(x) for x in raw][:length]:
            if b == 0xFF or b >= len(chars):
                break
            out += chars[b]
        return out

    @staticmethod
    def _vfo_freq(_vfo):
        digits = [int(d) for d in _vfo.freq]
        if all(d == 0xFF for d in digits) or all(d == 0 for d in digits):
            return 400125000
        value = 0
        for d in digits:
            value = value * 10 + (d % 10)
        return value * 10

    @staticmethod
    def _vfo_offset(_vfo):
        value = 0
        for d in _vfo.offset:
            d = int(d)
            value = value * 10 + (d % 10 if d != 0xFF else 0)
        return value * 100

    @staticmethod
    def _tone_to_index(val):
        mode, value, pol = _decode_tone(val)
        if mode == "Tone":
            label = "%.1f Hz" % value
        elif mode == "DTCS":
            label = "D%03i%s" % (value, "I" if pol == "R" else "N")
        else:
            return 0
        return TONE_LIST.index(label) if label in TONE_LIST else 0

    @staticmethod
    def _index_to_tone(index):
        label = TONE_LIST[index]
        if label == "Off":
            return 0
        if label.startswith("D"):
            return _encode_tone("DTCS", int(label[1:4]),
                                "R" if label.endswith("I") else "N")
        return _encode_tone("Tone", float(label.split()[0]), None)

    def _list_setting(self, name, label, options, value, doc, mask=None):
        value = int(value)
        if mask is not None:
            value &= mask
        rs = RadioSetting(name, label, RadioSettingValueList(
            options, current_index=value % len(options)))
        rs.set_doc(doc)
        return rs

    def _get_vfo_settings(self, index):
        _vfo = self._memobj.vfo[index]
        letter = "ABC"[index]
        grp = RadioSettingGroup("vfo%i" % index, "VFO %s" % letter)
        prefix = "vfo/%i." % index

        rs = RadioSetting(prefix + "freq", "Frequency (MHz)",
                          RadioSettingValueString(
                              0, 10, chirp_common.format_freq(
                                  self._vfo_freq(_vfo)),
                              autopad=False, charset="0123456789."))
        rs.set_doc("VFO %s frequency in MHz" % letter)
        grp.append(rs)

        rs = RadioSetting(prefix + "offset", "Offset (MHz)",
                          RadioSettingValueString(
                              0, 8, "%.4f" % (self._vfo_offset(_vfo) / 1e6),
                              autopad=False, charset="0123456789."))
        rs.set_doc("VFO %s repeater offset in MHz" % letter)
        grp.append(rs)

        for field, label, options, doc in [
                ("sftd", "Offset Direction", VFO_SFTD_LIST,
                 "Repeater offset direction"),
                ("step", "Tuning Step", VFO_STEP_LIST, "VFO tuning step"),
                ("am", "RX Modulation", VFO_MOD_LIST, "Receive modulation"),
                ("narrow", "Bandwidth", ["Wide", "Narrow"],
                 "Channel bandwidth"),
                ("txpower", "TX Power", [str(p) for p in POWER_LEVELS],
                 "Transmit power"),
                ("bcl", "Busy Channel Lockout", OFF_ON,
                 "Prevent transmitting while the channel is busy"),
                ("scode", "Signalling Group", SCODE_LIST,
                 "DTMF signalling code group"),
                ("scramble", "Scrambler", SCRAMBLE_LIST, "Voice scrambler"),
                ("encrypt", "Encryption", ENCRYPT_LIST,
                 "Voice encryption")]:
            grp.append(self._list_setting(prefix + field, label, options,
                                          getattr(_vfo, field),
                                          "VFO %s: %s" % (letter, doc),
                                          0x0F))

        for field, label in [("rxtone", "RX Tone"), ("txtone", "TX Tone")]:
            rs = RadioSetting(prefix + field, label, RadioSettingValueList(
                TONE_LIST,
                current_index=self._tone_to_index(int(getattr(_vfo,
                                                              field)))))
            rs.set_doc("VFO %s %s (CTCSS or DCS)" % (letter, label))
            grp.append(rs)
        return grp

    def get_settings(self):
        _mem = self._memobj
        groups = {}
        for key, title in SETTING_GROUPS:
            groups[key] = RadioSettingGroup(key, title)

        for group, obj, field, label, options, doc in LIST_SETTINGS:
            # The CPS reads these bytes masked and writes whole bytes.
            mask = 0x1F if re.match(r"key\dl$", field) else 0x0F
            if field.startswith("workmode"):
                mask = None
            groups[group].append(self._list_setting(
                "%s.%s" % (obj, field), label, options,
                getattr(getattr(_mem, obj), field), doc, mask))

        for field, label in [("scanlow", "VFO Scan Low (MHz)"),
                             ("scanhigh", "VFO Scan High (MHz)")]:
            value = min(max(int(getattr(_mem.settings3, field)), 18), 999)
            rs = RadioSetting("settings3." + field, label,
                              RadioSettingValueInteger(18, 999, value))
            rs.set_doc("VFO scan range limit in whole MHz")
            groups["basic"].append(rs)

        rs = RadioSetting("dtmf.curid", "DTMF Current ID",
                          RadioSettingValueString(
                              0, 5,
                              self._digits_to_str(_mem.dtmf.curid,
                                                  DTMF_CHARS, 5),
                              autopad=False,
                              charset=DTMF_CHARS + "abcd"))
        rs.set_doc("This radio's DTMF ID (up to 5 digits)")
        groups["dtmf"].append(rs)

        for i in range(DTMF_GROUPS_SHOWN):
            entry = _mem.dtmfcodes[i]
            rs = RadioSetting("dtmfcodes/%i.code" % i,
                              "DTMF Code Group %i" % (i + 1),
                              RadioSettingValueString(
                                  0, 6,
                                  self._digits_to_str(entry.code,
                                                      DTMF_CHARS, 6),
                                  autopad=False,
                                  charset=DTMF_CHARS + "abcd"))
            rs.set_doc("DTMF code group %i (up to 6 digits)" % (i + 1))
            groups["dtmf"].append(rs)

        zones = RadioSettingGroup("zones", "Zone Names")
        for i, zone in enumerate(_mem.zones):
            rs = RadioSetting("zones/%i.name" % i,
                              "Zone %i (channels %i-%i)" %
                              (i + 1, i * 99 + 1, i * 99 + 99),
                              RadioSettingValueString(
                                  0, 12, self._text(zone.name.get_raw()),
                                  autopad=False))
            rs.set_doc("Name shown for zone %i" % (i + 1))
            zones.append(rs)

        vfos = RadioSettingGroup("vfos", "VFO Settings")
        for i in range(3):
            vfos.append(self._get_vfo_settings(i))

        extra = [vfos, zones]
        if self._has_aprs:
            extra.append(self._get_aprs_settings())
        extra.append(self._get_modulation_settings())
        return RadioSettings(*([groups[k] for k, _ in SETTING_GROUPS] +
                               extra))

    @staticmethod
    def _mod_freq_value(raw):
        """Stored frequency, or 0 when the slot is empty."""
        raw = int(raw)
        return 0 if raw in (0, 0xFFFF) else raw

    @staticmethod
    def _mod_freq_str(band, value):
        if not value:
            return ""
        if band == "fm":
            return "%i.%02i" % divmod(value, 100)
        return "%i" % value

    @staticmethod
    def _mod_span(band):
        """The CPS frequency ranges for a band, as text."""
        return ", ".join(
            "%s-%s" % (RT950Pro._mod_freq_str(band, lo),
                       RT950Pro._mod_freq_str(band, hi))
            for lo, hi in MOD_BANDS[band][0])

    @staticmethod
    def _mod_freq_parse(band, text):
        """Parse a frequency typed in MHz (FM) or kHz, or None if blank."""
        text = text.strip()
        if not text:
            return None
        try:
            if band == "fm":
                value = int(round(float(text) * 100))
            else:
                value = int(text)
        except ValueError:
            raise InvalidValueError("Invalid frequency %r" % text)
        ranges, _, _, units = MOD_BANDS[band]
        if not any(lo <= value <= hi for lo, hi in ranges):
            allowed = RT950Pro._mod_span(band)
            raise InvalidValueError("%s frequency must be in %s %s" %
                                    (band.upper(), allowed, units))
        return value

    def _mod_freq(self, band, index):
        _mod = self._memobj.modulation
        if band == "ssb":
            return self._mod_freq_value(_mod.ssb[index].freq)
        return self._mod_freq_value(getattr(_mod, band + "freq")[index])

    def _get_modulation_settings(self):
        _mod = self._memobj.modulation
        top = RadioSettingGroup("modulation", "FM/AM/SSB Modulation")
        top.append(self._list_setting(
            "modulation.workmode", "Work Mode", MOD_WORKMODE_LIST,
            _mod.workmode, "Receiver tunes by frequency or by channel"))
        top.append(self._list_setting(
            "modulation.modmode", "Modulation Mode", MOD_MODE_LIST,
            _mod.modmode, "Receiver modulation in use"))

        for band, label in (("fm", "FM"), ("am", "AM"), ("ssb", "SSB")):
            units = MOD_BANDS[band][3]
            span = self._mod_span(band)
            grp = RadioSettingGroup("mod_" + band, label)
            if band != "fm":
                steps = AM_STEP_LIST if band == "am" else SSB_STEP_LIST
                grp.append(self._list_setting(
                    "modulation.%sstep" % band, "%s Step Freq" % label,
                    steps, getattr(_mod, band + "step"),
                    "%s tuning step" % label))
                grp.append(self._list_setting(
                    "modulation.%srxgain" % band, "%s Rx Gain" % label,
                    MOD_RXGAIN_LIST, getattr(_mod, band + "rxgain"),
                    "%s receive gain, or automatic gain control" % label))

            for i in range(MOD_CHANNELS):
                title = "Cur Freq" if i == 0 else "CH %i" % i
                sub = RadioSettingSubGroup("mod_%s_%i" % (band, i), title)
                prefix = "modch/%s/%i." % (band, i)
                freq = self._mod_freq(band, i)
                if i == 0 and not freq:
                    # The CPS shows the bottom of the band.
                    freq = MOD_BANDS[band][1]
                rs = RadioSetting(prefix + "freq", "Freq (%s)" % units,
                                  RadioSettingValueString(
                                      0, 6, self._mod_freq_str(band, freq),
                                      autopad=False,
                                      charset="0123456789."))
                if i == 0:
                    rs.set_doc("%s current frequency in %s (%s)" %
                               (label, units, span))
                else:
                    rs.set_doc("%s channel %i frequency in %s (%s); "
                               "blank for an empty channel" %
                               (label, i, units, span))
                sub.append(rs)
                if i == 0:
                    grp.append(sub)
                    continue

                if band == "ssb":
                    _ssb = _mod.ssb[i]
                    bandwidth = int(_ssb.bandwidth)
                    beat = int(_ssb.beat)
                    if not freq:
                        # The CPS resets empty channels to its defaults.
                        bandwidth, beat = SSB_BW_DEFAULT, 0
                    sub.append(self._list_setting(
                        prefix + "bandwidth", "Bandwidth", SSB_BW_LIST,
                        bandwidth,
                        "SSB channel %i receive bandwidth" % i))
                    if not SSB_BEAT_RANGE[0] <= beat <= SSB_BEAT_RANGE[1]:
                        beat = 0
                    rs = RadioSetting(prefix + "beat", "Beat Freq Offset (Hz)",
                                      RadioSettingValueInteger(
                                          SSB_BEAT_RANGE[0],
                                          SSB_BEAT_RANGE[1], beat))
                    rs.set_doc("SSB channel %i beat frequency offset in Hz"
                               % i)
                    sub.append(rs)

                _name = self._memobj.modnames[MOD_BANDS[band][2] + i]
                rs = RadioSetting(prefix + "name", "Name",
                                  RadioSettingValueString(
                                      0, 12, self._text(_name.name.get_raw()),
                                      autopad=False))
                rs.set_doc("%s channel %i name (up to 12 characters)" %
                           (label, i))
                sub.append(rs)
                grp.append(sub)
            top.append(grp)
        return top

    def _set_modch(self, band, index, field, element):
        _mod = self._memobj.modulation
        _name = self._memobj.modnames[MOD_BANDS[band][2] + index]
        if field == "freq":
            value = self._mod_freq_parse(band, str(element.value))
            if value is None:
                if index == 0:
                    # The CPS fills in the bottom of the band.
                    value = MOD_BANDS[band][1]
                else:
                    # As the CPS does: an empty channel loses its other
                    # fields.
                    value = 0
                    _name.name.set_raw(b"\xFF" * 12)
                    if band == "ssb":
                        _mod.ssb[index].bandwidth = SSB_BW_DEFAULT
                        _mod.ssb[index].beat = 0
            if band == "ssb":
                if value and not self._mod_freq(band, index):
                    # A new channel gets the defaults shown for empty
                    # ones; bandwidth and offset set with it come later.
                    _mod.ssb[index].bandwidth = SSB_BW_DEFAULT
                    _mod.ssb[index].beat = 0
                _mod.ssb[index].freq = value
            else:
                getattr(_mod, band + "freq")[index] = value
        elif not self._mod_freq(band, index):
            # As the CPS: an empty channel has no name, bandwidth or offset.
            return
        elif field == "name":
            value = str(element.value).rstrip()[:12]
            try:
                raw = value.encode("ascii")
            except UnicodeEncodeError:
                raise InvalidValueError("Names must be ASCII")
            _name.name.set_raw(raw.ljust(12, b"\xFF"))
        elif field == "bandwidth":
            _mod.ssb[index].bandwidth = int(element.value)
        elif field == "beat":
            _mod.ssb[index].beat = int(element.value)

    @staticmethod
    def _aprs_text(raw, encoding="ascii"):
        data = bytes(int(b) for b in raw)
        for stop in (b"\xFF", b"\x00"):
            data = data.split(stop)[0]
        return data.decode(encoding, "replace").strip()

    def _get_aprs_settings(self):
        _aprs = self._memobj.aprs
        grp = RadioSettingGroup("aprs", "APRS")

        def text(field, label, length, value, charset, doc):
            value = "".join(c for c in value.upper() if c in charset) \
                if charset is APRS_CALL_CHARS else \
                "".join(c for c in value if c in charset)
            rs = RadioSetting("aprs." + field, label,
                              RadioSettingValueString(0, length, value,
                                                      autopad=False,
                                                      charset=charset))
            rs.set_doc(doc)
            grp.append(rs)

        text("callsign", "Callsign", 6, self._aprs_text(_aprs.callsign),
             APRS_CALL_CHARS, "Station callsign, without the SSID")
        for field, label, options, mask, doc in APRS_LIST_SETTINGS:
            grp.append(self._list_setting(
                "aprs." + field, label, options,
                int(getattr(_aprs, field)) & mask, doc))
        text("path1", "Custom Path 1", 6, self._aprs_text(_aprs.path1),
             APRS_CALL_CHARS, "Custom digipeater path 1 (PATH1)")
        text("path2", "Custom Path 2", 6, self._aprs_text(_aprs.path2),
             APRS_CALL_CHARS, "Custom digipeater path 2 (PATH2)")
        text("message", "Custom Message", 40,
             self._aprs_text(_aprs.message, "gb2312"),
             chirp_common.CHARSET_ASCII, "Comment sent with beacons")

        grp.append(self._list_setting(
            "aprs.northsouth", "Latitude N/S", ["N", "S"],
            int(_aprs.northsouth != ord("N")),
            "Fixed position: north or south latitude"))
        grp.append(self._list_setting(
            "aprs.eastwest", "Longitude W/E", ["W", "E"],
            int(_aprs.eastwest != ord("W")),
            "Fixed position: west or east longitude"))
        for field, label, maximum in APRS_POSITION:
            rs = RadioSetting("aprs." + field, label,
                              RadioSettingValueInteger(
                                  0, maximum,
                                  min(int(getattr(_aprs, field)), maximum)))
            rs.set_doc("Fixed position: %s" % label.lower())
            grp.append(rs)

        alt = int(_aprs.altitude)
        if alt >= 0x8000:
            alt -= 0x10000
        rs = RadioSetting("aprs.altitude", "Altitude (m)",
                          RadioSettingValueInteger(-10000, 10000,
                                                   min(max(alt, -10000),
                                                       10000)))
        rs.set_doc("Fixed position altitude in metres (the CPS always "
                   "stores metres)")
        grp.append(rs)
        return grp

    def _set_aprs(self, field, element):
        _aprs = self._memobj.aprs
        if field in ("callsign", "path1", "path2", "message"):
            length = len(getattr(_aprs, field))
            value = str(element.value).strip()
            if field != "message":
                value = value.upper()
            try:
                raw = value.encode("gb2312" if field == "message"
                                   else "ascii")[:length]
            except UnicodeEncodeError:
                raise InvalidValueError("Invalid characters in %s" % field)
            raw = raw.ljust(length, b"\xFF")
            for i, b in enumerate(raw):
                getattr(_aprs, field)[i] = b
        elif field == "northsouth":
            _aprs.northsouth = ord("NS"[int(element.value)])
        elif field == "eastwest":
            _aprs.eastwest = ord("WE"[int(element.value)])
        elif field == "altitude":
            _aprs.altitude = int(element.value) & 0xFFFF
        else:
            setattr(_aprs, field, int(element.value))

    def _set_vfo(self, index, field, element):
        _vfo = self._memobj.vfo[index]
        value = str(element.value).strip()
        if field == "freq":
            try:
                hz = chirp_common.parse_freq(value)
            except ValueError:
                raise InvalidValueError("Invalid frequency %r" % value)
            if not 18000000 <= hz < 1000000000:
                raise InvalidValueError("Frequency out of range")
            digits = "%08i" % (hz // 10)
            for i, d in enumerate(digits):
                _vfo.freq[i] = int(d)
            # As the CPS: UHF from 300 MHz up
            _vfo.band = 1 if hz >= 300000000 else 0
        elif field == "offset":
            try:
                units = int(round(float(value or "0") * 10000))
            except ValueError:
                raise InvalidValueError("Invalid offset %r" % value)
            if not 0 <= units <= 9999999:
                raise InvalidValueError("Offset out of range")
            for i, d in enumerate("%07i" % units):
                _vfo.offset[i] = int(d)
        elif field in ("rxtone", "txtone"):
            setattr(_vfo, field, self._index_to_tone(int(element.value)))
        else:
            setattr(_vfo, field, int(element.value))
            # The CPS writes these bytes whole, with unused bits clear.
            if field in ("sftd", "scode"):
                _vfo.unknown2 = 0
            elif field in ("narrow", "encrypt", "am"):
                _vfo.unknown4 = 0

    @staticmethod
    def _encode_digits(value, chars, length):
        value = value.upper()[:length]
        bad = [c for c in value if c not in chars]
        if bad:
            raise InvalidValueError("Invalid DTMF character %r" % bad[0])
        raw = [chars.index(c) for c in value]
        return raw + [0xFF] * (length - len(raw))

    def _walk(self, settings):
        for element in settings:
            if isinstance(element, RadioSetting):
                yield element
            else:
                for sub in self._walk(element):
                    yield sub

    def set_settings(self, settings):
        _mem = self._memobj
        self._check_settings(settings)
        for element in self._walk(settings):
            if not element.changed():
                continue
            name = element.get_name()
            if name.startswith("vfo/"):
                index, field = name[4:].split(".")
                self._set_vfo(int(index), field, element)
            elif name.startswith("aprs."):
                self._set_aprs(name[5:], element)
            elif name.startswith("modch/"):
                band, rest = name[6:].split("/")
                index, field = rest.split(".")
                self._set_modch(band, int(index), field, element)
            elif name.startswith("zones/"):
                index = int(name.split("/")[1].split(".")[0])
                value = str(element.value).rstrip()[:12]
                try:
                    raw = value.encode("ascii")
                except UnicodeEncodeError:
                    raise InvalidValueError("Zone names must be ASCII")
                _mem.zones[index].name.set_raw(raw.ljust(12, b"\xFF"))
            elif name.startswith("dtmfcodes/"):
                index = int(name.split("/")[1].split(".")[0])
                raw = self._encode_digits(str(element.value).strip(),
                                          DTMF_CHARS, 6)
                for i, b in enumerate(raw):
                    _mem.dtmfcodes[index].code[i] = b
            elif name == "dtmf.curid":
                raw = self._encode_digits(str(element.value).strip(),
                                          DTMF_CHARS, 5)
                for i, b in enumerate(raw):
                    _mem.dtmf.curid[i] = b
            else:
                obj, field = name.split(".")
                setattr(getattr(_mem, obj), field, int(element.value))
                if field.startswith("workmode"):
                    # The CPS writes the byte whole.
                    _mem.settings1.u1a = 0

    def _check_settings(self, settings):
        """Reject combinations the CPS doesn't allow, before writing.

        Only checks groups the user changed, so an image that already
        holds odd values can still be saved.
        """
        # Compare what the user sees: get_settings() clamps odd stored
        # bytes for display, so unchanged fields come from the widgets too.
        values = {}
        changed = set()
        for element in self._walk(settings):
            values[element.get_name()] = element.value
            if element.changed():
                changed.add(element.get_name())

        def value(obj, field):
            return int(values["%s.%s" % (obj, field)])

        if {"settings3.scanlow", "settings3.scanhigh"} & changed:
            if value("settings3", "scanlow") > value("settings3",
                                                     "scanhigh"):
                raise InvalidValueError("VFO Scan Low must not be above "
                                        "VFO Scan High")
        for deg, mins, secs, limit, label in (
                ("latdeg", "latmin", "latsec", 90, "Latitude"),
                ("londeg", "lonmin", "lonsec", 180, "Longitude")):
            fields = {"aprs." + f for f in (deg, mins, secs)}
            if not fields & changed:
                continue
            if value("aprs", deg) == limit and (
                    value("aprs", mins) or value("aprs", secs)):
                raise InvalidValueError("%s cannot exceed %i degrees" %
                                        (label, limit))

    @classmethod
    def match_model(cls, filedata, filename):
        # Images saved by CHIRP carry metadata; raw dumps are not detected.
        return False


class RT950ProZone(RT950Pro):
    """One zone of an RT-950 Pro, shown as channels 1-99.

    Used when the radio is in Zone Channel Mode. Channel n of zone z is
    channel (z * 99 + n) of the parent radio, which holds the memory map
    and the settings.
    """
    _upper = ZONE_SIZE

    def __init__(self, parent, zone):  # pylint: disable=super-init-not-called
        self._parent = parent
        self._zone = zone
        self._offset = zone * ZONE_SIZE
        self._metadata = {}
        self.errors = []

    @property
    def _mmap(self):
        return self._parent._mmap

    @property
    def _memobj(self):
        return self._parent._memobj

    @property
    def _has_aprs(self):
        return self._parent._has_aprs

    @property
    def pipe(self):
        return self._parent.pipe

    def load_mmap(self, filename):
        self._parent.load_mmap(filename)

    def save_mmap(self, filename):
        self._parent.save_mmap(filename)

    def get_features(self):
        rf = super().get_features()
        rf.has_settings = False
        rf.has_sub_devices = False
        rf.memory_bounds = (1, ZONE_SIZE)
        return rf

    def get_sub_devices(self):
        return []

    def get_raw_memory(self, number):
        return self._parent.get_raw_memory(number + self._offset)

    def get_memory(self, number):
        mem = self._parent.get_memory(number + self._offset)
        mem.number = number
        return mem

    def set_memory(self, mem):
        mem = mem.dupe()
        mem.number += self._offset
        self._parent.set_memory(mem)

    def erase_memory(self, number):
        self._parent.erase_memory(number + self._offset)

    def get_settings(self):
        return self._parent.get_settings()

    def set_settings(self, settings):
        self._parent.set_settings(settings)
