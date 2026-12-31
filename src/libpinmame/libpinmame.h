// license:BSD-3-Clause

#pragma once

#ifdef __cplusplus
 #include <cstddef>
 #include <cstdint>
 #include <cstdarg>
#else
 #include <stddef.h>
 #include <stdint.h>
 #include <stdarg.h>
#endif

#ifdef __cplusplus
#define PINMAME_EXTERN_C extern "C"
#else
#define PINMAME_EXTERN_C
#endif

#ifdef _MSC_VER
#define PINMAMEAPI PINMAME_EXTERN_C __declspec(dllexport)
#define PINMAMECALLBACK __stdcall
#else
#define PINMAMEAPI PINMAME_EXTERN_C __attribute__((visibility("default")))
#define PINMAMECALLBACK
#endif

// enums with a fixed underlying type: C++11, Clang in any C mode, C23 (not yet in MSVC's C compiler)
#if defined(__cplusplus) || defined(__clang__) || (defined(__STDC_VERSION__) && __STDC_VERSION__ >= 202311L && !defined(_MSC_VER))
#define PINMAME_FIXED_ENUMS 1
#else
#define PINMAME_FIXED_ENUMS 0
#endif

#define PINMAME_MAX_PATH 512
#define PINMAME_MAX_MECHSW 20
#define PINMAME_ACCUMULATOR_SAMPLES 8192 // from mixer.c

#define UINT32 uint32_t
#define UINT8  uint8_t

typedef struct MsgPluginAPI MsgPluginAPI;


typedef enum {
	PINMAME_LOG_LEVEL_DEBUG = 0,
	PINMAME_LOG_LEVEL_INFO = 1,
	PINMAME_LOG_LEVEL_ERROR = 2
} PINMAME_LOG_LEVEL;

typedef enum {
	PINMAME_STATUS_OK = 0,
	PINMAME_STATUS_CONFIG_NOT_SET = 1,
	PINMAME_STATUS_GAME_NOT_FOUND = 2,
	PINMAME_STATUS_GAME_ALREADY_RUNNING = 3,
	PINMAME_STATUS_EMULATOR_NOT_RUNNING = 4,
	PINMAME_STATUS_MECH_HANDLE_MECHANICS = 5,
	PINMAME_STATUS_MECH_NO_INVALID = 6,
	PINMAME_STATUS_FILE_TYPE_INVALID = 7,
	PINMAME_STATUS_ROM_NOT_FOUND = 8
} PINMAME_STATUS;

typedef enum {
	PINMAME_FILE_TYPE_ROMS = 0,
	PINMAME_FILE_TYPE_NVRAM = 1,
	PINMAME_FILE_TYPE_SAMPLES = 2,
	PINMAME_FILE_TYPE_CONFIG = 3,
	PINMAME_FILE_TYPE_HIGHSCORE = 4
} PINMAME_FILE_TYPE;

typedef enum {
	PINMAME_DMD_MODE_BRIGHTNESS = 0,
	PINMAME_DMD_MODE_RAW = 1
} PINMAME_DMD_MODE;

typedef enum {
	PINMAME_AUDIO_FORMAT_INT16 = 0,
	PINMAME_AUDIO_FORMAT_FLOAT = 1
} PINMAME_AUDIO_FORMAT;

typedef enum {
	PINMAME_SOUND_MODE_DEFAULT = 0,
	PINMAME_SOUND_MODE_ALTSOUND = 1,
	PINMAME_SOUND_MODE_PINSOUND = 2,
	PINMAME_SOUND_MODE_PINSOUND_RECORDINGS = 3
} PINMAME_SOUND_MODE;

typedef enum {
	PINMAME_DISPLAY_TYPE_SEG16 = 0,                  // 16 segments
	PINMAME_DISPLAY_TYPE_SEG16R = 1,                 // 16 segments with comma and period reversed
	PINMAME_DISPLAY_TYPE_SEG10 = 2,                  // 9 segments and comma
	PINMAME_DISPLAY_TYPE_SEG9 = 3,                   // 9 segments
	PINMAME_DISPLAY_TYPE_SEG8 = 4,                   // 7 segments and comma
	PINMAME_DISPLAY_TYPE_SEG8D = 5,                  // 7 segments and period
	PINMAME_DISPLAY_TYPE_SEG7 = 6,                   // 7 segments
	PINMAME_DISPLAY_TYPE_SEG87 = 7,                  // 7 segments, comma every three
	PINMAME_DISPLAY_TYPE_SEG87F = 8,                 // 7 segments, forced comma every three
	PINMAME_DISPLAY_TYPE_SEG98 = 9,                  // 9 segments, comma every three
	PINMAME_DISPLAY_TYPE_SEG98F = 10,                // 9 segments, forced comma every three
	PINMAME_DISPLAY_TYPE_SEG7S = 11,                 // 7 segments, small
	PINMAME_DISPLAY_TYPE_SEG7SC = 12,                // 7 segments, small, with comma
	PINMAME_DISPLAY_TYPE_SEG16S = 13,                // 16 segments with split top and bottom line
	PINMAME_DISPLAY_TYPE_DMD = 14,                   // DMD Display
	PINMAME_DISPLAY_TYPE_VIDEO = 15,                 // VIDEO Display
	PINMAME_DISPLAY_TYPE_SEG16N = 16,                // 16 segments without commas
	PINMAME_DISPLAY_TYPE_SEG16D = 17,                // 16 segments with periods only
	PINMAME_DISPLAY_TYPE_SEGALL = 0x1f,              // maximum segment definition number
	PINMAME_DISPLAY_TYPE_IMPORT = 0x20,              // Link to another display layout
	PINMAME_DISPLAY_TYPE_SEGMASK = 0x3f,             // Note that CORE_IMPORT must be part of the segmask as well!
	PINMAME_DISPLAY_TYPE_SEGHIBIT = 0x40,
	PINMAME_DISPLAY_TYPE_SEGREV = 0x80,
	PINMAME_DISPLAY_TYPE_NODISP = 0x200,
	PINMAME_DISPLAY_TYPE_VIDEO_ROT90 = 0x400,
	PINMAME_DISPLAY_TYPE_VIDEO_DMD = 0x800,           // a VIDEO display in the DMD's place: show it where a DMD is
	PINMAME_DISPLAY_TYPE_SEG8H = PINMAME_DISPLAY_TYPE_SEG8 | PINMAME_DISPLAY_TYPE_SEGHIBIT,
	PINMAME_DISPLAY_TYPE_SEG7H = PINMAME_DISPLAY_TYPE_SEG7 | PINMAME_DISPLAY_TYPE_SEGHIBIT,
	PINMAME_DISPLAY_TYPE_SEG87H = PINMAME_DISPLAY_TYPE_SEG87 | PINMAME_DISPLAY_TYPE_SEGHIBIT,
	PINMAME_DISPLAY_TYPE_SEG87FH = PINMAME_DISPLAY_TYPE_SEG87F | PINMAME_DISPLAY_TYPE_SEGHIBIT,
	PINMAME_DISPLAY_TYPE_SEG7SH = PINMAME_DISPLAY_TYPE_SEG7S | PINMAME_DISPLAY_TYPE_SEGHIBIT,
	PINMAME_DISPLAY_TYPE_SEG7SCH = PINMAME_DISPLAY_TYPE_SEG7SC | PINMAME_DISPLAY_TYPE_SEGHIBIT
} PINMAME_DISPLAY_TYPE;

typedef enum {
	PINMAME_MOD_OUTPUT_TYPE_SOLENOID = 0, // Solenoid output type
	PINMAME_MOD_OUTPUT_TYPE_LAMP = 1,     // Lamp output type
	PINMAME_MOD_OUTPUT_TYPE_GI = 2,       // Global Illumination output type
	PINMAME_MOD_OUTPUT_TYPE_ALPHASEG = 3, // Alpha Numeric segment output type
} PINMAME_MOD_OUTPUT_TYPE;

#if PINMAME_FIXED_ENUMS
typedef enum : uint64_t {
#else
enum { // GCC gives values above 32 bits a wider type; MSVC's C compiler truncates them
#endif
	PINMAME_HARDWARE_GEN_WPCALPHA_1 = 0x0000000000001,  // Alpha-numeric display S11 sound, Dr Dude 10/90
	PINMAME_HARDWARE_GEN_WPCALPHA_2 = 0x0000000000002,  // Alpha-numeric display,  - The Machine BOP 4/91
	PINMAME_HARDWARE_GEN_WPCDMD = 0x0000000000004,      // Dot Matrix Display, Terminator 2 7/91 - Party Zone 10/91
	PINMAME_HARDWARE_GEN_WPCFLIPTRON = 0x0000000000008, // Fliptronic flippers, Addams Family 2/92 - Twilight Zone 5/93
	PINMAME_HARDWARE_GEN_WPCDCS = 0x0000000000010,      // DCS Sound system, Indiana Jones 10/93 - Popeye 3/94
	PINMAME_HARDWARE_GEN_WPCSECURITY = 0x0000000000020, // Security chip, World Cup Soccer 3/94 - Jackbot 10/95
	PINMAME_HARDWARE_GEN_WPC95DCS = 0x0000000000040,    // Hybrid WPC95 driver + DCS sound, Who Dunnit
	PINMAME_HARDWARE_GEN_WPC95 = 0x0000000000080,       // Integrated boards, Congo 3/96 - Cactus Canyon 2/99
	PINMAME_HARDWARE_GEN_S11 = 0x0000080000000,         // No external sound board
	PINMAME_HARDWARE_GEN_S11X = 0x0000000000100,        // S11C sound board
	PINMAME_HARDWARE_GEN_S11A = PINMAME_HARDWARE_GEN_S11X,
	PINMAME_HARDWARE_GEN_S11B = PINMAME_HARDWARE_GEN_S11X,
	PINMAME_HARDWARE_GEN_S11B2 = 0x0000000000200,       // Jokerz! sound board
	PINMAME_HARDWARE_GEN_S11C = 0x0000000000400,        // No CPU board sound
	PINMAME_HARDWARE_GEN_S9 = 0x0000000000800,          // S9 CPU, 4x7+1x4
	PINMAME_HARDWARE_GEN_DE = 0x0000000001000,          // DE AlphaSeg
	PINMAME_HARDWARE_GEN_DEDMD16 = 0x0000000002000,     // DE 128x16
	PINMAME_HARDWARE_GEN_DEDMD32 = 0x0000000004000,     // DE 128x32
	PINMAME_HARDWARE_GEN_DEDMD64 = 0x0000000008000,     // DE 192x64
	PINMAME_HARDWARE_GEN_S7 = 0x0000000010000,          // S7 CPU
	PINMAME_HARDWARE_GEN_S6 = 0x0000000020000,          // S6 CPU
	PINMAME_HARDWARE_GEN_S4 = 0x0000000040000,          // S4 CPU
	PINMAME_HARDWARE_GEN_S3C = 0x0000000080000,         // S3 CPU No Chimes
	PINMAME_HARDWARE_GEN_S3 = 0x0000000100000,
	PINMAME_HARDWARE_GEN_BY17 = 0x0000000200000,
	PINMAME_HARDWARE_GEN_BY35 = 0x0000000400000,
	PINMAME_HARDWARE_GEN_STMPU100 = 0x0000000800000,    // Stern MPU - 100
	PINMAME_HARDWARE_GEN_STMPU200 = 0x0000001000000,    // Stern MPU - 200
	PINMAME_HARDWARE_GEN_ASTRO = 0x0000002000000,       // Unknown Astro game, Stern hardware
	PINMAME_HARDWARE_GEN_HNK = 0x0000004000000,         // Hankin
	PINMAME_HARDWARE_GEN_BYPROTO = 0x0000008000000,     // Bally Bow & Arrow prototype
	PINMAME_HARDWARE_GEN_BY6803 = 0x0000010000000,
	PINMAME_HARDWARE_GEN_BY6803A = 0x0000020000000,
	PINMAME_HARDWARE_GEN_BOWLING = 0x0000040000000,     // Big Ball Bowling, Stern hardware
	PINMAME_HARDWARE_GEN_GTS1 = 0x0000100000000,        // GTS1
	PINMAME_HARDWARE_GEN_GTS80 = 0x0000200000000,       // GTS80
	PINMAME_HARDWARE_GEN_GTS80A = PINMAME_HARDWARE_GEN_GTS80,
	PINMAME_HARDWARE_GEN_GTS80B = 0x0000400000000,      // GTS80B
	PINMAME_HARDWARE_GEN_RECEL = 0x0000800000000,       // Recel System III
	PINMAME_HARDWARE_GEN_WS = 0x0004000000000,          // Whitestar
	PINMAME_HARDWARE_GEN_WS_1 = 0x0008000000000,        // Whitestar with extra RAM
	PINMAME_HARDWARE_GEN_WS_2 = 0x0010000000000,        // Whitestar with extra DMD
	PINMAME_HARDWARE_GEN_GTS3 = 0x0020000000000,        // GTS3
	PINMAME_HARDWARE_GEN_ZAC1 = 0x0040000000000,
	PINMAME_HARDWARE_GEN_ZAC2 = 0x0080000000000,
	PINMAME_HARDWARE_GEN_SAM = 0x0100000000000,         // Stern SAM
	PINMAME_HARDWARE_GEN_ALVG = 0x0200000000000,        // Alvin G Hardware
	PINMAME_HARDWARE_GEN_ALVG_DMD2 = 0x0400000000000,   // Alvin G Hardware, with more shades
	PINMAME_HARDWARE_GEN_MRGAME = 0x0800000000000,      // Mr.Game Hardware
	PINMAME_HARDWARE_GEN_SLEIC = 0x1000000000000,       // Sleic Hardware
	PINMAME_HARDWARE_GEN_WICO = 0x2000000000000,        // Wico Hardware
	PINMAME_HARDWARE_GEN_SPA = 0x4000000000000,         // Stern PA
	PINMAME_HARDWARE_GEN_P2K = 0x8000000000000,         // Midway Pinball 2000
	PINMAME_HARDWARE_GEN_PINHECK = 0x10000000000000,    // Spooky pinHeck
	PINMAME_HARDWARE_GEN_CAPCOM = 0x20000000000000,     // Capcom
	PINMAME_HARDWARE_GEN_SPIKE1 = 0x40000000000000,     // Stern SPIKE 1
	PINMAME_HARDWARE_GEN_PROCGAME = 0x80000000000000,   // P-ROC game (pyprocgame, SkeletonGame)
	PINMAME_HARDWARE_GEN_SPOOKY = 0x200000000000000,    // Spooky, Warden board (the game a process of its own)
	PINMAME_HARDWARE_GEN_CGC = 0x400000000000000,       // Chicago Gaming (the game a native process)
	PINMAME_HARDWARE_GEN_ALLWPC = 0x00000000000ff,      // All WPC
	PINMAME_HARDWARE_GEN_ALLS11 = 0x000008000ff00,      // All Sys11
	PINMAME_HARDWARE_GEN_ALLBY35 = 0x0000047e00000,     // All Bally35 and derivatives
	PINMAME_HARDWARE_GEN_ALLS80 = 0x0000600000000,      // All GTS80
	PINMAME_HARDWARE_GEN_LLWS = 0x001c000000000,        // All Whitestar
#if PINMAME_FIXED_ENUMS
} PINMAME_HARDWARE_GEN;
#else
};
typedef uint64_t PINMAME_HARDWARE_GEN;
#endif

typedef enum {
	PINMAME_GAME_DRIVER_FLAGS_ORIENTATION_MASK = 0x0007,
	PINMAME_GAME_DRIVER_FLAGS_ORIENTATION_FLIP_X = 0x0001,          // mirror everything in the X direction
	PINMAME_GAME_DRIVER_FLAGS_ORIENTATION_FLIP_Y = 0x0002,          // mirror everything in the Y direction
	PINMAME_GAME_DRIVER_FLAGS_ORIENTATION_SWAP_XY = 0x0004,         // mirror along the top-left/bottom-right diagonal
	PINMAME_GAME_DRIVER_FLAGS_GAME_NOT_WORKING = 0x0008,
	PINMAME_GAME_DRIVER_FLAGS_GAME_UNEMULATED_PROTECTION = 0x0010,  // game's protection not fully emulated
	PINMAME_GAME_DRIVER_FLAGS_GAME_WRONG_COLORS = 0x0020,           // colors are totally wrong
	PINMAME_GAME_DRIVER_FLAGS_GAME_IMPERFECT_COLORS = 0x0040,       // colors are not 100% accurate, but close
	PINMAME_GAME_DRIVER_FLAGS_GAME_IMPERFECT_GRAPHICS = 0x0080,     // graphics are wrong/incomplete
	PINMAME_GAME_DRIVER_FLAGS_GAME_NO_COCKTAIL = 0x0100,            // screen flip support is missing
	PINMAME_GAME_DRIVER_FLAGS_GAME_NO_SOUND = 0x0200,               // sound is missing
	PINMAME_GAME_DRIVER_FLAGS_GAME_IMPERFECT_SOUND = 0x0400,        // sound is known to be wrong
	PINMAME_GAME_DRIVER_FLAGS_NOT_A_DRIVER = 0x4000,                // set by the fake "root" driver_0 and by "containers"
} PINMAME_GAME_DRIVER_FLAGS;

typedef enum {
	PINMAME_MECH_FLAGS_LINEAR = 0x00,
	PINMAME_MECH_FLAGS_NONLINEAR = 0x01,
	PINMAME_MECH_FLAGS_CIRCLE = 0x00,
	PINMAME_MECH_FLAGS_STOPEND = 0x02,
	PINMAME_MECH_FLAGS_REVERSE = 0x04,
	PINMAME_MECH_FLAGS_ONESOL = 0x00,
	PINMAME_MECH_FLAGS_ONEDIRSOL = 0x10,
	PINMAME_MECH_FLAGS_TWODIRSOL = 0x20,
	PINMAME_MECH_FLAGS_TWOSTEPSOL = 0x40,
	PINMAME_MECH_FLAGS_FOURSTEPSOL = (PINMAME_MECH_FLAGS_TWODIRSOL | PINMAME_MECH_FLAGS_TWOSTEPSOL),
	PINMAME_MECH_FLAGS_SLOW = 0x00,
	PINMAME_MECH_FLAGS_FAST = 0x80,
	PINMAME_MECH_FLAGS_STEPSW = 0x00,
	PINMAME_MECH_FLAGS_LENGTHSW = 0x100
} PINMAME_MECH_FLAGS;

#if PINMAME_FIXED_ENUMS
typedef enum : unsigned int {
#else
typedef enum { // same size as unsigned int
#endif
	PINMAME_KEYCODE_A = 0,
	PINMAME_KEYCODE_B = 1,
	PINMAME_KEYCODE_C = 2,
	PINMAME_KEYCODE_D = 3,
	PINMAME_KEYCODE_E = 4,
	PINMAME_KEYCODE_F = 5,
	PINMAME_KEYCODE_G = 6,
	PINMAME_KEYCODE_H = 7,
	PINMAME_KEYCODE_I = 8,
	PINMAME_KEYCODE_J = 9,
	PINMAME_KEYCODE_K = 10,
	PINMAME_KEYCODE_L = 11,
	PINMAME_KEYCODE_M = 12,
	PINMAME_KEYCODE_N = 13,
	PINMAME_KEYCODE_O = 14,
	PINMAME_KEYCODE_P = 15,
	PINMAME_KEYCODE_Q = 16,
	PINMAME_KEYCODE_R = 17,
	PINMAME_KEYCODE_S = 18,
	PINMAME_KEYCODE_T = 19,
	PINMAME_KEYCODE_U = 20,
	PINMAME_KEYCODE_V = 21,
	PINMAME_KEYCODE_W = 22,
	PINMAME_KEYCODE_X = 23,
	PINMAME_KEYCODE_Y = 24,
	PINMAME_KEYCODE_Z = 25,
	PINMAME_KEYCODE_NUMBER_0 = 26,
	PINMAME_KEYCODE_NUMBER_1 = 27,
	PINMAME_KEYCODE_NUMBER_2 = 28,
	PINMAME_KEYCODE_NUMBER_3 = 29,
	PINMAME_KEYCODE_NUMBER_4 = 30,
	PINMAME_KEYCODE_NUMBER_5 = 31,
	PINMAME_KEYCODE_NUMBER_6 = 32,
	PINMAME_KEYCODE_NUMBER_7 = 33,
	PINMAME_KEYCODE_NUMBER_8 = 34,
	PINMAME_KEYCODE_NUMBER_9 = 35,
	PINMAME_KEYCODE_KEYPAD_0 = 36,
	PINMAME_KEYCODE_KEYPAD_1 = 37,
	PINMAME_KEYCODE_KEYPAD_2 = 38,
	PINMAME_KEYCODE_KEYPAD_3 = 39,
	PINMAME_KEYCODE_KEYPAD_4 = 40,
	PINMAME_KEYCODE_KEYPAD_5 = 41,
	PINMAME_KEYCODE_KEYPAD_6 = 42,
	PINMAME_KEYCODE_KEYPAD_7 = 43,
	PINMAME_KEYCODE_KEYPAD_8 = 44,
	PINMAME_KEYCODE_KEYPAD_9 = 45,
	PINMAME_KEYCODE_F1 = 46,
	PINMAME_KEYCODE_F2 = 47,
	PINMAME_KEYCODE_F3 = 48,
	PINMAME_KEYCODE_F4 = 49,
	PINMAME_KEYCODE_F5 = 50,
	PINMAME_KEYCODE_F6 = 51,
	PINMAME_KEYCODE_F7 = 52,
	PINMAME_KEYCODE_F8 = 53,
	PINMAME_KEYCODE_F9 = 54,
	PINMAME_KEYCODE_F10 = 55,
	PINMAME_KEYCODE_F11 = 56,
	PINMAME_KEYCODE_F12 = 57,
	PINMAME_KEYCODE_ESCAPE = 58,
	PINMAME_KEYCODE_GRAVE_ACCENT = 59,
	PINMAME_KEYCODE_MINUS = 60,
	PINMAME_KEYCODE_EQUALS = 61,
	PINMAME_KEYCODE_BACKSPACE = 62,
	PINMAME_KEYCODE_TAB = 63,
	PINMAME_KEYCODE_LEFT_BRACKET = 64,
	PINMAME_KEYCODE_RIGHT_BRACKET = 65,
	PINMAME_KEYCODE_ENTER = 66,
	PINMAME_KEYCODE_SEMICOLON = 67,
	PINMAME_KEYCODE_QUOTE = 68,
	PINMAME_KEYCODE_BACKSLASH = 69,
	PINMAME_KEYCODE_COMMA = 71,
	PINMAME_KEYCODE_PERIOD = 72,
	PINMAME_KEYCODE_SLASH = 73,
	PINMAME_KEYCODE_SPACE = 74,
	PINMAME_KEYCODE_INSERT = 75,
	PINMAME_KEYCODE_DELETE = 76,
	PINMAME_KEYCODE_HOME = 77,
	PINMAME_KEYCODE_END = 78,
	PINMAME_KEYCODE_PAGE_UP = 79,
	PINMAME_KEYCODE_PAGE_DOWN = 80,
	PINMAME_KEYCODE_LEFT = 81,
	PINMAME_KEYCODE_RIGHT = 82,
	PINMAME_KEYCODE_UP = 83,
	PINMAME_KEYCODE_DOWN = 84,
	PINMAME_KEYCODE_KEYPAD_DIVIDE = 85,
	PINMAME_KEYCODE_KEYPAD_MULTIPLY = 86,
	PINMAME_KEYCODE_KEYPAD_SUBTRACT = 87,
	PINMAME_KEYCODE_KEYPAD_ADD = 88,
	PINMAME_KEYCODE_KEYPAD_ENTER = 90,
	PINMAME_KEYCODE_PRINT_SCREEN = 91,
	PINMAME_KEYCODE_PAUSE = 92,
	PINMAME_KEYCODE_LEFT_SHIFT = 93,
	PINMAME_KEYCODE_RIGHT_SHIFT = 94,
	PINMAME_KEYCODE_LEFT_CONTROL = 95,
	PINMAME_KEYCODE_RIGHT_CONTROL = 96,
	PINMAME_KEYCODE_LEFT_ALT = 97,
	PINMAME_KEYCODE_RIGHT_ALT = 98,
	PINMAME_KEYCODE_SCROLL_LOCK = 99,
	PINMAME_KEYCODE_NUM_LOCK = 100,
	PINMAME_KEYCODE_CAPS_LOCK = 101,
	PINMAME_KEYCODE_LEFT_SUPER = 102,
	PINMAME_KEYCODE_RIGHT_SUPER = 103,
	PINMAME_KEYCODE_MENU = 104
} PINMAME_KEYCODE;

typedef struct {
	const char* name;
	const char* clone_of;
	const char* description;
	const char* year;
	const char* manufacturer;
	uint32_t flags;
	int32_t found;
} PinmameGame;

// Audit state of a ROM file, reported in PinmameRom::state. UNKNOWN until the ROM has been audited by
// PinmameAuditGameRom. The other values are PinMAME's internal AUD_* codes, which are also the values
// VPinMAME's IRom::get_State reports
typedef enum {
	PINMAME_ROM_STATE_UNKNOWN          = 0x00,
	PINMAME_ROM_STATE_OK               = 0x01,
	PINMAME_ROM_STATE_NEED_REDUMP      = 0x02,
	PINMAME_ROM_STATE_NOT_FOUND        = 0x04,
	PINMAME_ROM_STATE_NOT_AVAILABLE    = 0x08,
	PINMAME_ROM_STATE_BAD_CHECKSUM     = 0x10,
	PINMAME_ROM_STATE_MEMORY_ERROR     = 0x20,
	PINMAME_ROM_STATE_LENGTH_MISMATCH  = 0x40,
	PINMAME_ROM_STATE_NEED_DUMP        = 0x80
} PINMAME_ROM_STATE;

// One ROM file of a game's romset, as defined by the game driver. The 'exp' fields hold the values the
// driver expects; length, checksum and state describe what PinmameAuditGameRom found on disk (all 0
// before an audit). When no file is found, 'length' and 'checksum' keep the values passed in (0 from
// PinmameGetGameRoms, or those of an earlier audit), as VPinMAME's IRom does
typedef struct {
	const char* name;
	uint32_t flags;       // flags of the memory region the ROM belongs to (e.g. 0x20 marks a sound-only region)
	uint32_t expLength;   // expected length in bytes, summed over the ROM's chunks
	uint32_t expChecksum; // expected CRC32, 0 when the driver doesn't record one
	uint32_t length;      // length in bytes of the file found on disk
	uint32_t checksum;    // CRC32 of the file found on disk
	int32_t  state;       // a PINMAME_ROM_STATE value
} PinmameRom;

typedef struct {
	PINMAME_DISPLAY_TYPE type;
	int32_t top;
	int32_t left;
	int32_t length;
	int32_t width;
	int32_t height;
	int32_t depth; // How the frame handed to cb_OnDisplayUpdated is packed: 2 or 4 bits per dot for a DMD,
	               // and for a VIDEO display 24 (three bytes per pixel, r,g,b), 16 (one uint16_t per pixel,
	               // 5.6.5, red in the high bits) or, only with a plugin host set by PinmameSetMsgAPI,
	               // 32 (four bytes per pixel, b,g,r,a, alpha always 255)
} PinmameDisplayLayout;

typedef struct {
	PINMAME_AUDIO_FORMAT format;
	int channels;
	double sampleRate;
	double framesPerSecond;
	int samplesPerFrame;
	int bufferSize;
} PinmameAudioInfo;

typedef struct {
	int swNo;
	int state;
} PinmameSwitchState;

typedef struct {
	int solNo;
	int state;
} PinmameSolenoidState;

typedef struct {
	int lampNo;
	int state;
} PinmameLampState;

typedef struct {
	int giNo;
	int state;
} PinmameGIState;

typedef struct {
	int ledNo;
	int chgSeg;
	int state;
} PinmameLEDState;

typedef struct {
	int swNo;
	int startPos;
	int endPos;
	int pulse;
} PinmameMechSwitchConfig;

typedef struct {
	int type;
	int sol1;
	int sol2;
	int length;
	int steps;
	int initialPos;
	int acc;
	int ret;
	PinmameMechSwitchConfig sw[PINMAME_MAX_MECHSW];
} PinmameMechConfig;

typedef struct {
	int type;
	int length;
	int steps;
	int pos;
	int speed;
} PinmameMechInfo;

typedef struct {
	int sndNo;
} PinmameSoundCommand;

typedef struct {
	int nvramNo;
	uint8_t oldStat;
	uint8_t currStat;
} PinmameNVRAMState;

typedef struct {
	const char* name;
	PINMAME_KEYCODE code;
	unsigned int standardcode;
} PinmameKeyboardInfo;

typedef void (PINMAMECALLBACK *PinmameGameCallback)(PinmameGame* p_game, void* const p_userData);
typedef void (PINMAMECALLBACK *PinmameRomCallback)(PinmameRom* p_rom, void* const p_userData);
typedef void (PINMAMECALLBACK *PinmameOnStateUpdatedCallback)(int state, void* const p_userData);
typedef void (PINMAMECALLBACK *PinmameOnDisplayAvailableCallback)(int index, int displayCount, PinmameDisplayLayout* p_displayLayout, void* const p_userData);
typedef void (PINMAMECALLBACK *PinmameOnDisplayUpdatedCallback)(int index, void* p_displayData, PinmameDisplayLayout* p_displayLayout, void* const p_userData);
typedef int (PINMAMECALLBACK *PinmameOnAudioAvailableCallback)(PinmameAudioInfo* p_audioInfo, void* const p_userData);
typedef int (PINMAMECALLBACK *PinmameOnAudioUpdatedCallback)(void* p_buffer, int samples, void* const p_userData);
typedef void (PINMAMECALLBACK *PinmameOnMechAvailableCallback)(int mechNo, PinmameMechInfo* p_mechInfo, void* const p_userData);
typedef void (PINMAMECALLBACK *PinmameOnMechUpdatedCallback)(int mechNo, PinmameMechInfo* p_mechInfo, void* const p_userData);
typedef void (PINMAMECALLBACK *PinmameOnSolenoidUpdatedCallback)(PinmameSolenoidState* p_solenoidState, void* const p_userData);
typedef void (PINMAMECALLBACK *PinmameOnConsoleDataUpdatedCallback)(void* p_data, int size, void* const p_userData);
typedef int (PINMAMECALLBACK *PinmameIsKeyPressedFunction)(PINMAME_KEYCODE keycode, void* const p_userData);
typedef void (PINMAMECALLBACK *PinmameOnLogMessageCallback)(PINMAME_LOG_LEVEL logLevel, const char* format, va_list args, void* const p_userData);
typedef void (PINMAMECALLBACK *PinmameOnSoundCommandCallback)(int boardNo, int cmd, void* const p_userData);

typedef struct {
	const PINMAME_AUDIO_FORMAT audioFormat;
	const int sampleRate;
	const char vpmPath[PINMAME_MAX_PATH];
	PinmameOnStateUpdatedCallback cb_OnStateUpdated;
	PinmameOnDisplayAvailableCallback cb_OnDisplayAvailable;
	PinmameOnDisplayUpdatedCallback cb_OnDisplayUpdated;
	PinmameOnAudioAvailableCallback cb_OnAudioAvailable;
	PinmameOnAudioUpdatedCallback cb_OnAudioUpdated;
	PinmameOnMechAvailableCallback cb_OnMechAvailable;
	PinmameOnMechUpdatedCallback cb_OnMechUpdated;
	PinmameOnSolenoidUpdatedCallback cb_OnSolenoidUpdated;
	PinmameOnConsoleDataUpdatedCallback cb_OnConsoleDataUpdated;
	PinmameIsKeyPressedFunction fn_IsKeyPressed;
	PinmameOnLogMessageCallback cb_OnLogMessage;
	PinmameOnSoundCommandCallback cb_OnSoundCommand;
} PinmameConfig;

PINMAMEAPI PINMAME_STATUS PinmameGetGame(const char* const p_name, PinmameGameCallback callback, void* const p_userData);
PINMAMEAPI PINMAME_STATUS PinmameGetGames(PinmameGameCallback callback, void* const p_userData);
// Calls back once per ROM file the named game defines, reporting the expected values; the fields
// describing what is on disk (length, checksum, state) are left to 0. The callback must not keep the
// PinmameRom pointer but may copy the struct, its 'name' field stays valid
PINMAMEAPI PINMAME_STATUS PinmameGetGameRoms(const char* const p_name, PinmameRomCallback callback, void* const p_userData);
// Audits one ROM file of the named game against the files on disk, filling p_rom with the expected
// values plus the found length, checksum and a PINMAME_ROM_STATE. For a clone the ROM is also searched
// in its parent's romset. When strict is 0 the expected checksum is used to locate and verify the file
// (a renamed file can be found by its CRC), when nonzero only the exact file name is accepted and the
// checksum is always recomputed. The caller may pass the struct obtained from PinmameGetGameRoms; its
// checksum field distinguishes a file never found (PINMAME_ROM_STATE_NOT_AVAILABLE) from one that was
// previously found but is now missing (PINMAME_ROM_STATE_NOT_FOUND)
PINMAMEAPI PINMAME_STATUS PinmameAuditGameRom(const char* const p_gameName, const char* const p_romName, const int strict, PinmameRom* const p_rom);
// Nonzero when a romset file for the named game is accessible, for a clone also when only its parent's is
PINMAMEAPI int PinmameIsGameRomsetAvailable(const char* const p_name);
PINMAMEAPI void PinmameSetConfig(const PinmameConfig* const p_config);
// Overrides the folder searched for a file type, which otherwise is a folder below PinmameConfig::vpmPath ("roms",
// "nvram", ...). Several folders can be given separated by ';'. The override is kept across PinmameSetConfig() calls,
// NULL or "" removes it again, which resets the type to that default folder (a relative one like "roms" if
// PinmameSetConfig() wasn't called yet). Paths can't be changed while a game is running
PINMAMEAPI PINMAME_STATUS PinmameSetPath(const PINMAME_FILE_TYPE fileType, const char* const p_path);
// The folder(s) currently searched for a file type, or NULL for an unknown type or if neither PinmameSetConfig() nor
// PinmameSetPath() set one yet. Owned by libpinmame and valid until the next PinmameSetPath() or PinmameSetConfig()
PINMAMEAPI const char* PinmameGetPath(const PINMAME_FILE_TYPE fileType);
PINMAMEAPI int PinmameGetCheat();
PINMAMEAPI void PinmameSetCheat(const int cheat);
// MAME's -record/-playback, for the next PinmameRun(): <name>.inp in the "inp" folder holds the keys, <name>.sw the
// switches set with PinmameSetSwitch(), <name>.nv the NVRAM the recording started from. The emulated real-time clock
// starts at the time of the recording in both runs. A playback ignores PinmameSetSwitch(). NULL or "" turns it off
PINMAMEAPI PINMAME_STATUS PinmameSetRecord(const char* const p_name);
PINMAMEAPI PINMAME_STATUS PinmameSetPlayback(const char* const p_name);
PINMAMEAPI int PinmameGetHandleKeyboard();
PINMAMEAPI void PinmameSetHandleKeyboard(const int handleKeyboard);
PINMAMEAPI int PinmameGetHandleMechanics();
PINMAMEAPI void PinmameSetHandleMechanics(const int handleMechanics);
PINMAMEAPI PINMAME_DMD_MODE PinmameGetDmdMode();
PINMAMEAPI void PinmameSetDmdMode(const PINMAME_DMD_MODE dmdMode);
PINMAMEAPI PINMAME_SOUND_MODE PinmameGetSoundMode();
PINMAMEAPI void PinmameSetSoundMode(const PINMAME_SOUND_MODE soundMode);
PINMAMEAPI PINMAME_STATUS PinmameRun(const char* const p_name);
PINMAMEAPI int PinmameIsRunning();
PINMAMEAPI PINMAME_STATUS PinmamePause(const int pause);
PINMAMEAPI int PinmameIsPaused();
PINMAMEAPI PINMAME_STATUS PinmameReset();
PINMAMEAPI void PinmameStop();
PINMAMEAPI PINMAME_HARDWARE_GEN PinmameGetHardwareGen();
PINMAMEAPI int PinmameGetSwitch(const int swNo);
PINMAMEAPI void PinmameSetSwitch(const int swNo, const int state);
PINMAMEAPI void PinmameSetSwitches(const PinmameSwitchState* const p_states, const int numSwitches);
PINMAMEAPI uint32_t PinmameGetSolenoidMask(const int low);
PINMAMEAPI void PinmameSetSolenoidMask(const int low, const uint32_t mask);
PINMAMEAPI PINMAME_MOD_OUTPUT_TYPE PinmameGetModOutputType(const int output, const int no);
PINMAMEAPI void PinmameSetModOutputType(const int output, const int no, const PINMAME_MOD_OUTPUT_TYPE type);
PINMAMEAPI void PinmameSetTimeFence(const double timeInS);
// PinmameGetChanged* and PinmameGetNewSoundCommands report what changed since the previous call, kept once for the whole
// process: poll each of them from a single thread and a single consumer (concurrent or separate callers split the changes)
PINMAMEAPI int PinmameGetMaxSolenoids();
// With modulated or physical outputs (PinmameSetSolenoidMask(2, ...)) a solenoid's state is a level; a coil may report
// less than full while on (Capcom's flippers report their strength setting), so treat any state above 0 as on
PINMAMEAPI int PinmameGetSolenoid(const int solNo);
PINMAMEAPI int PinmameGetChangedSolenoids(PinmameSolenoidState* const p_changedStates);
PINMAMEAPI int PinmameGetMaxLamps();
PINMAMEAPI int PinmameGetLamp(const int lampNo);
PINMAMEAPI int PinmameGetChangedLamps(PinmameLampState* const p_changedStates);
PINMAMEAPI int PinmameGetMaxGIs();
PINMAMEAPI int PinmameGetGI(const int giNo);
PINMAMEAPI int PinmameGetChangedGIs(PinmameGIState* const p_changedStates);
PINMAMEAPI int PinmameGetMaxLEDs();
PINMAMEAPI int PinmameGetChangedLEDs(const uint64_t mask, const uint64_t, PinmameLEDState* const p_changedStates);
PINMAMEAPI int PinmameGetMaxMechs();
PINMAMEAPI int PinmameGetMech(const int mechNo);
PINMAMEAPI PINMAME_STATUS PinmameSetMech(const int mechNo, const PinmameMechConfig* const p_mechConfig);
PINMAMEAPI int PinmameGetMaxSoundCommands();
PINMAMEAPI int PinmameGetNewSoundCommands(PinmameSoundCommand* const p_newCommands);
PINMAMEAPI int PinmameGetDIP(const int dipBank);
PINMAMEAPI void PinmameSetDIP(const int dipBank, const int value);

/* MAME mixer channels: what the "~" on-screen menu adjusts on Windows (e.g. "YM2151 #0 Ch1 (Lt)").
   Channels are allocated by the sound drivers at machine start, so these only answer while the
   machine is running. Levels are 0..100, the mixer's own scale. The setter is safe from any
   thread: the change is queued and applied on the emulation thread at the next audio frame. */
PINMAMEAPI int PinmameGetMixerChannelCount();
PINMAMEAPI const char* PinmameGetMixerChannelName(const int channel);
PINMAMEAPI int PinmameGetMixerChannelLevel(const int channel);
PINMAMEAPI int PinmameGetMixerChannelDefaultLevel(const int channel);
PINMAMEAPI void PinmameSetMixerChannelLevel(const int channel, const int level);
PINMAMEAPI int PinmameGetMaxNVRAM();
PINMAMEAPI int PinmameGetNVRAM(PinmameNVRAMState* const p_nvramStates);
PINMAMEAPI int PinmameGetChangedNVRAM(PinmameNVRAMState* const p_nvramStates);
PINMAMEAPI int PinmameReadMainCPUByte(uint32_t address, uint8_t* const p_value);
PINMAMEAPI int PinmameReadMainCPUMemory(uint32_t address, uint8_t* const p_buffer, int size);
PINMAMEAPI int PinmameWriteMainCPUMemory(uint32_t address, const uint8_t* const p_buffer, int size);
PINMAMEAPI const uint8_t* PinmameGetRawMemoryRegion(const int region);
PINMAMEAPI size_t PinmameGetRawMemoryRegionLength(const int region);
PINMAMEAPI void PinmameSetUserData(void* const p_userData);

// If defined, libPinMame will implement the core controller messages for display, input & output state queries
PINMAMEAPI void PinmameSetMsgAPI(MsgPluginAPI* msgPluginAPI, unsigned int endpointId);

// Provide a 'Pinball Memory Maps' (see https://github.com/tomlogic/pinmame-nvram-maps) to expose additional internal game states
PINMAMEAPI void PinmameSetMemMap(uint8_t* platform, size_t platformSize, uint8_t* game, size_t gameSize);

// Provide a 'PinMAME game definition' (see https://github.com/vpinball/pinmame-game-defs) to name the emulated machine's I/O states.
// The data is copied. It applies to every following PinmameRun() until replaced, so set it (or clear it with NULL/0) before each
// game is started; it can't be changed while a game is running (PINMAME_STATUS_GAME_ALREADY_RUNNING)
PINMAMEAPI PINMAME_STATUS PinmameSetGameDef(const uint8_t* game, size_t gameSize);

// 1 while the first start of a set puts its files together from what its owner downloaded (America's Most Haunted: the
// ROM files' zip and the SD card's; Evil Dead: the game's own download). The machine's start waits for it, so PinmameIsRunning() stays 2 meanwhile: a host
// that waits there shows p_text, one short line for a person, and *p_fraction, 0 to 1 (-1: not known yet). 0 when
// nothing is being set up. 2 instead of 1 while a machine whose game is a process of its own loads it, which it does at
// every start (Evil Dead). Callable from any thread, never waits
PINMAMEAPI int PinmameGetSetupProgress(char* const p_text, const int size, float* const p_fraction);

// Why the running set's game, a process of its own, did not start or has ended since, once the machine runs
// (PinmameIsRunning() == 1): an empty string while it runs, or when the set has no such game. For the Spooky sets (Evil Dead); a P-ROC game has
// PinmameGetProcGameError(). The machine runs on without its game, so a host that cares ends it and says why
PINMAMEAPI PINMAME_STATUS PinmameGetGameError(char* const p_buffer, const int size);

// Name the P-ROC game (pyprocgame, SkeletonGame) the "procgame" set runs: the directory that holds its config.yaml or
// config/machine.yaml. It applies to every following PinmameRun() of that set until replaced; set it before the game is
// started (PINMAME_STATUS_GAME_ALREADY_RUNNING otherwise). PINMAME_STATUS_GAME_NOT_FOUND in a build without P-ROC games
PINMAMEAPI PINMAME_STATUS PinmameSetProcGameDir(const char* const p_dir);

// A P-ROC game that is not installed but is there as its maker's package: p_procDir is the folder the games are in
// (<table>/pinmame/proc), p_name the game ("TNA"), the package <table>/pinmame/roms/tna-gamecode.pkg with its owner's
// key beside it (tna-gamecode.key); an empty p_name is the first package's, in capitals. Or a zip in either folder: one of
// the game's folder, or Dutch Pinball's zips of Bride of Pinbot 2.0 (the full 1.16 and the update 1.21). Makes p_procDir/p_name from it, once: blocks for a minute or so, and calls
// p_progress on the calling thread a few times a second (one short line for a person, 0 to 1), for a loading screen.
// PINMAME_STATUS_OK: made, the folder can be named to PinmameSetProcGameDir; PINMAME_STATUS_GAME_NOT_FOUND with an empty
// p_error: there is nothing to make it from; any other: p_error says why it could not be made, and nothing was
typedef void (PINMAMECALLBACK *PinmameOnProcGameSetupCallback)(const char* p_text, float fraction, void* const p_userData);
PINMAMEAPI PINMAME_STATUS PinmameSetUpProcGame(const char* const p_procDir, const char* const p_name, PinmameOnProcGameSetupCallback p_progress, void* const p_userData, char* const p_error, const int size);

// Why the procgame set's game did not start, once the machine runs (PinmameIsRunning() == 1): an empty string when
// it started, else the reason ("the game process exited before the game was ready: ImportError: ..."). A machine
// whose game did not start runs with nothing behind it, so a host should check this and stop it.
// PINMAME_STATUS_EMULATOR_NOT_RUNNING before then, PINMAME_STATUS_GAME_NOT_FOUND in a build without P-ROC games
PINMAMEAPI PINMAME_STATUS PinmameGetProcGameError(char* const p_buffer, const int size);

// A P-ROC game made for its own machine (a P3-ROC, machineType pdb: Spooky's Total Nuclear Annihilation) has no
// VPinMAME numbers: its switches, coils and RGB LEDs go by the names in its machine yaml. For such a game the functions
// below give a host that face; the numbered state (PinmameGetChangedLamps...) means nothing for it, and a numbered
// switch is not passed on to it. Fork only.
//
// They read a block the game process publishes and never wait on the game; they may be called from any thread, and
// while no game runs (they then answer PINMAME_PROCGAME_NAMES_NO_GAME, 0 or nothing). An index is a position in the
// name table, from 0, fixed while the game runs. What "changed since the last call" is kept for ONE caller per
// function and starts over when the game stops.
typedef enum {
	PINMAME_PROCGAME_NAMES_NO_GAME = 0,   // no P-ROC game runs
	PINMAME_PROCGAME_NAMES_NOT_READY = 1, // the game is starting
	PINMAME_PROCGAME_NAMES_NONE = 2,      // the game runs and speaks VPinMAME numbers
	PINMAME_PROCGAME_NAMES_READY = 3
} PINMAME_PROCGAME_NAMES;

typedef enum {
	PINMAME_PROCGAME_NAME_SWITCH = 0,
	PINMAME_PROCGAME_NAME_COIL = 1,
	PINMAME_PROCGAME_NAME_LED = 2
} PINMAME_PROCGAME_NAME_KIND;

typedef struct {
	int index;
	int value;
} PinmameProcGameChange;

PINMAMEAPI PINMAME_PROCGAME_NAMES PinmameGetProcGameNamesState();
PINMAMEAPI int PinmameGetProcGameNameCount(const PINMAME_PROCGAME_NAME_KIND kind);
// The name of an item into p_buffer; PINMAME_STATUS_EMULATOR_NOT_RUNNING outside the table or before the names are ready
PINMAMEAPI PINMAME_STATUS PinmameGetProcGameName(const PINMAME_PROCGAME_NAME_KIND kind, const int index, char* const p_buffer, const int size);
// A switch: state 1 active, 0 inactive (normally-closed switches are the game side's business). By name it may be set
// while the game is starting and reaches the game when it is ready; an unknown name is reported once (stderr).
// "Starting" begins when the procgame machine starts its game (its machine init, after PinmameRun()): a call made
// with no game (PINMAME_PROCGAME_NAMES_NO_GAME) is dropped, not kept. So a host must not set a switch before its own
// Run has seen the machine running (PinmameIsRunning() == 1), which is when a table's Controller.Run returns
PINMAMEAPI PINMAME_STATUS PinmameSetProcGameSwitch(const int index, const int state);
PINMAMEAPI PINMAME_STATUS PinmameSetProcGameSwitchByName(const char* const p_name, const int state);
// Up to maxChanges (index, value) rows of what changed since the last call, returned as their count; rows that do not
// fit come at the next call, none is dropped. The first call for a game gives every item once.
//  Coils: value is the level, 0 (off) to 100 (percent driven). A coil that was driven at any time since the last call
//         is reported driven at this call and its return to 0 at the next call at the earliest, however short the pulse
//  LEDs:  value is the colour as an OLE_COLOR, 0x00BBGGRR (what VBScript's RGB(r, g, b) gives)
PINMAMEAPI int PinmameGetProcGameChangedCoils(PinmameProcGameChange* const p_changes, const int maxChanges);
PINMAMEAPI int PinmameGetProcGameChangedLEDs(PinmameProcGameChange* const p_changes, const int maxChanges);
// 1 while the game has its flippers enabled (the flippers of such a table are flipped by the table)
PINMAMEAPI int PinmameGetProcGameFlippersEnabled();
// Score displays outside the P3-ROC (the game's lines to its display board, "<command>:<display>:<text>"): one row per
// line in the order they came, index = the display, value = the command; the text is that display's newest
PINMAMEAPI int PinmameGetProcGameChangedDisplays(PinmameProcGameChange* const p_changes, const int maxChanges);
PINMAMEAPI PINMAME_STATUS PinmameGetProcGameDisplayText(const int display, char* const p_buffer, const int size);
// American Pinball's games (Hot Wheels, Galactic Tank Force) also speak VPMU's numbers, so the ordinary calls (PinmameSetSwitch,
// PinmameGetChangedLamps, ...) drive them too; switches may be set once PinmameSetProcGameDir has named the game. What such a
// game shows on its screen by name comes here, a line at a time: "A <id> <0|1>". 1 when there was one
PINMAMEAPI int PinmameGetProcGameScreenEvent(char* const p_buffer, const int size);

// A Stern SPIKE 2 game, run by the "spike2" set as a native process beside the host (64-bit ARM Linux hosts that run
// 32-bit ARM programs; src/spike2/spike2_public.h says what the directory holds and how the numbers run: switches
// 1000 + the game's id, solenoids 1000 + node * 16 + index or the map's small numbers, lamps 1000 + node * 100 + LED
// index or the map's groups, an RGB group's state being its colour). NULL strings read as ""
typedef struct {
	const char* p_dir;            // the title's place: its tree, the OS stage, the helper, the map, the saved data
	const char* p_map;            // the map's name, what the table calls the game; "" = the directory's only map
	const char* p_stage;          // where the game's sandbox is built, a tmpfs directory; "" = /tmp/s2stage
	const char* p_lcdOutput;      // the panel the machine's LCD goes to (a connector name); "" = no LCD
	const char* p_waylandDisplay; // the compositor the LCD host joins as a client,
	const char* p_xdgRuntimeDir;  //   and where its socket is
	const char* p_gpuDir;         // the directory of the GPU userspace the LCD host may load
} PinmameSpike2Game;

// Name the game the "spike2" set runs. It applies to every following PinmameRun() of that set until replaced or
// cleared with NULL; set it before the game is started (PINMAME_STATUS_GAME_ALREADY_RUNNING otherwise). From then on
// PinmameSetSwitch() keeps what a table sets before the machine runs. PINMAME_STATUS_GAME_NOT_FOUND in a build
// without SPIKE 2
PINMAMEAPI PINMAME_STATUS PinmameSetSpike2Game(const PinmameSpike2Game* const p_game);

// Where a table's SPIKE 2 game is: the directory to name as PinmameSpike2Game.p_dir, written to p_dir, for a host that
// knows the table's folder and not how a game is laid out in it (a set in <table>/pinmame/roms, or <table>/spike2).
// p_map "" or NULL: any game at all (cheap: no archive is read, so it can be asked before a table loads); a map's
// name: that map is there. PINMAME_STATUS_GAME_NOT_FOUND when the folder holds none, or p_dir is too small.
PINMAMEAPI PINMAME_STATUS PinmameFindSpike2Game(const char* const p_tableDir, const char* const p_map, char* const p_dir, const int dirSize);

// Start the named game's process now, ahead of PinmameRun(): a SPIKE 2 game boots for most of a minute, and a host
// that knows its table early can let it boot while the table loads. PinmameRun("spike2") adopts it;
// PinmameCancelSpike2Prestart() stops one that no run adopted. PINMAME_STATUS_GAME_NOT_FOUND when nothing was started
// (no game named, or the directory holds several titles and no map is named)
PINMAMEAPI PINMAME_STATUS PinmamePrestartSpike2Game();
PINMAMEAPI void PinmameCancelSpike2Prestart(const char* const p_why);

// 1 once the running spike2 machine's game is alive (it answers switches and drives lamps). playStarts != 0: the
// table begins to play now, as a host says that waited for this behind its loading screen - the table's switches go
// to the game a moment later, once its balls have settled
PINMAMEAPI int PinmameIsSpike2GameReady(const int playStarts);

// 1 while a Stern card image in the selected game's folder is being set up (the game folder, the OS stage and the
// map are made from it, once, at the first launch: one to four minutes). The machine's start waits for it, so
// PinmameIsRunning() stays 2 meanwhile: a host that waits there shows p_text, one short line for a person
// ("Unpacking the game (3.1 of 7.9 GB)"), and *p_fraction, 0 to 1 (-1: not known yet). 0 when no setup runs.
// A setup that fails is the start's error (PinmameGetSpike2Error). Callable from any thread, never waits
PINMAMEAPI int PinmameGetSpike2SetupProgress(char* const p_text, const int size, float* const p_fraction);

// Why the spike2 set's game did not start, once the machine runs (PinmameIsRunning() == 1): an empty string when it
// started. PINMAME_STATUS_EMULATOR_NOT_RUNNING before then, PINMAME_STATUS_GAME_NOT_FOUND in a build without SPIKE 2
PINMAMEAPI PINMAME_STATUS PinmameGetSpike2Error(char* const p_buffer, const int size);

// The running spike2 machine's other display, where the title has one (Star Wars' playfield LCD, 480x272): what the
// game draws on the CPU board's second output, at the panel's size. PinmameGetSpike2Display2Size: 1 and the size once
// the game has drawn a frame there, else 0. PinmameCopySpike2Display2: copies the newest frame (R, G, B, A bytes, top
// row first, pitch bytes a row) when it is not the one *p_serial names (start with 0), updates *p_serial and returns
// 1; 0 when there is nothing newer or the size is not the display's. For a render thread: it does not wait for the game
PINMAMEAPI int PinmameGetSpike2Display2Size(int* const p_width, int* const p_height);
PINMAMEAPI int PinmameCopySpike2Display2(uint8_t* const p_rgba, const int pitch, const int width, const int height, uint32_t* const p_serial);

// 1 if the named game's map says the table's own sound of that name stays silent (the machine plays its own)
PINMAMEAPI int PinmameIsSpike2SoundMuted(const char* const p_name);
