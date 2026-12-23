// license:BSD-3-Clause

/* PinMAME Spooky subsystem - the block of memory PinMAME and the game's process share

   Plain C, no PinMAME header: this file is the whole contract, and the game process (UnityStandin's
   Bridge.cs) mirrors it by offset. PinMAME maps it, writes the header and starts the process, which
   refuses a block of another size or version.

   Nothing here blocks PinMAME: it never waits for the other side. What the game process writes in more
   than one word is guarded by a count that is odd while it is written; a read that meets a write keeps
   what the last one took. */

#pragma once

#include <stdint.h>

#define SPOOKY_SHM_MAGIC   0x4B4F5053u /* "SPOK" */
#define SPOOKY_SHM_VERSION 1u

#define SPOOKY_SHM_OUTPUTS 64
#define SPOOKY_SHM_LEDS    256
#define SPOOKY_SHM_SWRING  1024       /* a power of two, as is the sound's */
#define SPOOKY_SHM_AUDIO   16384      /* stereo frames */
#define SPOOKY_SHM_WIDTH   1280
#define SPOOKY_SHM_HEIGHT  720
#define SPOOKY_SHM_PICTURES 3

/* STARTING with a text: the set is being made, once */
enum { SPOOKY_STAGE_STARTING = 0, SPOOKY_STAGE_LOADING = 1, SPOOKY_STAGE_READY = 2, SPOOKY_STAGE_FAILED = 3 };

typedef struct {
  uint32_t magic, version, size;                   /*     0  PinMAME, before the process starts */
  volatile uint32_t stage;                         /*    12  the game's: SPOOKY_STAGE_* */
  volatile uint32_t heartbeat;                     /*    16  the game's board thread, once a millisecond */
  volatile float fraction;                         /*    20  of the loading, -1 unknown */
  volatile uint32_t host_stop;                     /*    24  1: the game is to end */
  volatile uint32_t host_frames;                   /*    28  counted once a video frame: the game stands still while it does */
  char text[256];                                  /*    32  what it is doing, or why it failed */

  /* the board's outputs */
  volatile uint32_t out_count;                     /*   288  odd while they are written */
  uint32_t led_count;                              /*   292 */
  volatile uint8_t level[SPOOKY_SHM_OUTPUTS];      /*   296  0-255; a pulse is held on for a table to see it */
  uint32_t pulses[SPOOKY_SHM_OUTPUTS];             /*   360  how often each went on */
  int16_t servo[SPOOKY_SHM_OUTPUTS];               /*   616  degrees, or a continuous servo's value; -1: not set */
  float stepper_mm;                                /*   744 */
  volatile uint8_t cabinet_lights, flippers_on, slings_on, sign; /* 748; the sign's number + 1, 0 while it is off */
  uint8_t led[SPOOKY_SHM_LEDS][3];                 /*   752  red, green, blue */

  /* the switches: PinMAME writes sw_head and the ring, the game sw_tail. number * 2 + active */
  volatile uint32_t sw_head, sw_tail;              /*  1520 */
  volatile uint16_t sw_ring[SPOOKY_SHM_SWRING];    /*  1528 */

  /* the sound: counts of stereo frames, free running */
  uint32_t audio_rate;                             /*  3576 */
  volatile uint32_t audio_write, audio_read;       /*  3580 */
  volatile uint32_t audio_asked;                   /*  3588  frames PinMAME has asked for, there or not: it takes sound while this moves */
  int16_t audio[SPOOKY_SHM_AUDIO][2];              /*  3592 */

  /* the picture: 0x00RRGGBB, top row first. picture_newest counts pictures; number n lies in n % 3 */
  volatile uint32_t picture_newest;                /* 69128 */
  volatile uint32_t picture_count[SPOOKY_SHM_PICTURES]; /* odd while that one is written */
  uint8_t pad2[69632 - 69144];
  uint32_t picture[SPOOKY_SHM_PICTURES][SPOOKY_SHM_WIDTH * SPOOKY_SHM_HEIGHT]; /* 69632, a page's start */
} SpookyShm;
