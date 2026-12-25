// license:BSD-3-Clause

/* PinMAME Spooky subsystem - what the driver (src/wpc/spooky.c) calls. Plain C, no PinMAME header.

   Spooky's later machines run their game as a Unity program on a PC and drive the playfield through one
   serial board, the Warden. Unity's player is x86-64 only, but the game's rules are .NET code: they run
   here on an ARM .NET runtime in a process of its own, with a stand-in for Unity's engine and the board's
   model (UnityStandin). The process is started from the folder "spooky" beside this library (or
   SPOOKY_HOST in the environment), and shares a block of memory with PinMAME (SpookyShm.h).

   A set is a folder on the ROM path: game/ as the cabinet has it, and standin/ with what was read out of
   Unity's files for the stand-in (scene.json, look/). The first start makes both from the maker's download beside
   them. No file of the maker's is in PinMAME or beside it. */

#pragma once

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
  const char *set;     /* the set's folder. It need not be there when package is: the first start makes it */
  const char *package; /* what the maker offers for download, or a zip of the set, to make it from; "" when there is none */
  const char *version; /* the game's version, which the package must be */
  const char *state;   /* the folder for what the game writes */
  const char *rest;    /* switches active at rest, "66,13,..." : the board has them so before the game asks */
  const char *gain;    /* dB the game's sound is lifted by, "" for none */
  unsigned timeout_ms; /* how long the game may stand still while it loads */
} spooky_start_info;

/* Starts the game and waits until it has loaded; 0 with the reason in error when it does not */
int spooky_game_start(const spooky_start_info *info, char *error, unsigned error_size);
void spooky_game_stop(void);
/* Whether a set's folder has all it needs: 0 asks for the package */
int spooky_game_set_whole(const char *set);
/* 1 while the game runs; when it has ended by itself, why, in reason */
int spooky_game_running(char *reason, unsigned reason_size);
/* While spooky_game_start waits: 1 the set is being made (the first start), 2 the game loads; what it is doing, and how
   much of it is done (-1: unknown). Any thread */
int spooky_game_loading(char *text, unsigned text_size, float *fraction);

/* A switch, from any thread: it is with the game's board when this returns */
void spooky_game_switch(int number, int active);
/* An output as it is now, 0-255, from any thread */
int spooky_game_output(int number);
int spooky_game_flippers_on(void);
int spooky_game_slings_on(void);

/* Once a video frame: counts it for the game, and takes the outputs the getters below read */
void spooky_game_frame(void);
unsigned spooky_game_leds(void);
const unsigned char *spooky_game_led(unsigned index); /* red, green, blue */
int spooky_game_cabinet_lights(void);
int spooky_game_servo(int output);
float spooky_game_stepper(void);
int spooky_game_sign(void); /* the now-serving sign's number, -1 while it is off or where there is none */
unsigned spooky_game_pulses(int output);

/* The newest picture into dst, pitch pixels a row, 1 when it is new since the last call */
int spooky_game_picture(unsigned *dst, int pitch, int width, int height);

/* The sound: up to frames stereo frames, how many there were */
unsigned spooky_game_audio_rate(void);
unsigned spooky_game_audio(short *dst, unsigned frames);

#ifdef __cplusplus
}
#endif
