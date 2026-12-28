// license:BSD-3-Clause

/* cgc-run - what the helper process (cgc_run.cpp) and the games it runs share.

   The helper makes the program's surroundings, starts it and answers its devices. A cgc_game is what one
   kind of machine adds: which program, what is changed in it, and its board. */

#pragma once

#include "cgc_devices.h"
#include "cgc_native.h"

#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include <sys/types.h>

void say(const char *format, ...) __attribute__((format(printf, 1, 2)));
int memory_file(const char *name, uint64_t size);
uint8_t *physical(uint32_t page);         // a page of the machine's physical memory, as the program's /dev/mem has it

// The program and its devices, once it runs
struct cgc_run
{
	cgc_native_block &block;
	cgc_memory &memory;
	cgc_devices &devices;
	pid_t game;
	std::function<void (uint64_t now)> presses; // the switches the command line works, for a packet: they come to press()
	int dumb;                 // the program's pictures, each buffer at its handle << 24
};

class cgc_game
{
public:
	virtual ~cgc_game() = default;

	// ---- before the program runs. The child process calls none of it but stage()
	virtual const char *program() const = 0;                                  // its path on the machine; its folder is the current one
	virtual std::vector<std::string> environment() const = 0;                 // beside PATH, TERM, SHELL and USER
	virtual bool change(std::vector<uint8_t> &program, std::string &error) = 0; // the changes made to it for this run
	virtual uint32_t fram_size() const = 0;
	virtual std::vector<uint32_t> calls() const = 0;                          // the system calls those changes make: numbers ARM does not use
	virtual bool data_folders() const { return false; }                       // the folders in the program's own are bound as they are, not file by file
	virtual std::string kept_out() const { return ""; }                        // a folder of the set that the program never opens
	virtual bool own_devices() const { return false; }                        // a program whose devices are a library in its own process, or not calls at all: none of its calls comes here
	virtual int listen_port() const { return 0; }                             // a port of the program's own network, for listener()
	virtual void in_set(const std::string &folder) { (void)folder; }
	virtual void prepare(const cgc_native_block &block) { (void)block; }      // what the host gave, for stage()
	using stage_file = std::function<void (const std::string &path, const std::string &text)>; // a path that ends in / is a folder; a text "->name" makes a link, "=name" is the machine's own file of that name
	virtual void stage(const stage_file &put) const { (void)put; }
	virtual const char *title() const = 0;

	// ---- the machine
	virtual void listener(int fd) { (void)fd; }                               // before start()
	virtual void start(cgc_run &run) = 0;
	virtual void finish() {}                                                  // the run is over: its threads end
	virtual int device(const std::string &path, cgc_devices::kind kind) { (void)path; (void)kind; return -1; } // a descriptor for a device of its own
	// One of calls(): the result, and in `packet` whether the board has had its outputs. false ends the run, with why
	virtual bool call(uint32_t nr, uint32_t a0, uint32_t a1, uint32_t a2, uint64_t now, int64_t &result, bool &packet, std::string &why) = 0;
	virtual void after_call() {}                                              // once the program goes on from it
	virtual void after_ioctl(uint32_t req, uint32_t arg) { (void)req; (void)arg; }
	virtual const uint8_t *fram() = 0;
	virtual bool fram_ready() const { return true; }                          // it is a machine's, not yet empty
	virtual bool press(int index, bool closed) = 0;                           // false: not in this packet any more
	virtual std::string switch_name(int index) const { (void)index; return ""; }
	virtual std::string summary() const = 0;
};

// The machine's parameters, as the library gives them: "key=value"
std::unique_ptr<cgc_game> make_pulp_fiction(const std::vector<std::string> &options);
std::unique_ptr<cgc_game> make_wpc_remake(const std::vector<std::string> &options);
std::unique_ptr<cgc_game> make_cactus_canyon(const std::vector<std::string> &options);
std::unique_ptr<cgc_game> make_arabian_nights(const std::vector<std::string> &options);
std::unique_ptr<cgc_game> make_funhouse(const std::vector<std::string> &options);
std::unique_ptr<cgc_game> make_whirlwind(const std::vector<std::string> &options);
