// license:BSD-3-Clause

/* GameHost, SPIKE 2 - VPMU's device model in the helper (spike2-run model=vpmu).

   src/spike2/vpmu holds the device model of the VPMU project as it is: the SPIKE 2 node boards from their
   firmware. This is what stands between it and the helper: the game's memory (the game runs natively here,
   VPMU emulates it), the game's calls on the node bus as the helper's filter hands them over, and the
   switches a host closes. Plan: the fork's notes, spike2-pinmame-driver-plan.md, section 21. */

#pragma once

#include <cstdint>
#include <functional>
#include <string>
#include <vector>
#include <utility>

class spike2_vpmu
{
public:
	spike2_vpmu();
	~spike2_vpmu();

	// game: the title's program file; folder: the title's folder, for the boards' firmware files (their
	// versions); fitted: the node addresses of the optional boards that are there, a bit each;
	// cabinet: the model code a blank store's identity record gets
	bool start(const std::string &game, const std::string &folder, uint32_t fitted, const std::string &cabinet, std::function<void(const std::string &)> log, std::string &why);

	// A write of the game's to the node bus, its buffer still in the game (thread tid): the call's result
	long bus_write(int tid, uint32_t buf, uint32_t len, uint64_t now_ns);
	// A read: the bytes handed over, 0 for none, a negative errno; or WAIT: nothing yet, ask again at
	// now_ns + wait_ns (the game's own read timing: VMIN 0 with a VTIME)
	static constexpr long WAIT = -100000;
	long bus_read(int tid, uint32_t buf, uint32_t len, uint64_t now_ns, uint64_t &wait_ns);
	void set_read_timing(uint8_t vmin, uint8_t vtime);

	// A switch on a board's input, closed or open, as a host or a table has it
	void set_switch(uint8_t node, uint8_t input, bool closed, uint64_t now_ns);
	// A board input as the game sees it now: the host's switches and what the boards' mechanisms close
	bool switch_closed(uint8_t node, uint8_t input) const;
	// VPMU's mech i (its numbering: a node's motor channels and steppers in node order, then the toys a coil
	// or LED lines drive): a toy's place 0-1000, a stepper's steps; false when there is no mech i
	bool mech(unsigned i, int16_t &position, bool &moving, uint64_t now_ns) const;

	// The CPU board's own devices (model=vpmu with the CPU board: plan 21). An ioctl of the game's on the SPI
	// descriptor (slot -1) or on the I2C descriptor of a slot (0 and up), its argument still in the game: the
	// call's result; hold_ns: how long the transfer takes on the machine (the answer is held that long)
	long cpu_ioctl(int slot, int tid, uint32_t req, uint32_t arg, uint64_t now_ns, uint64_t &hold_ns);
	// An I2C descriptor closed: its slave is forgotten
	void i2c_closed(int slot);
	// The machine's store, an EEPROM's 64 KB (0x50, 0x51): false when there is no such EEPROM
	bool store(uint16_t slave, std::vector<uint8_t> &bytes) const;
	void set_store(uint16_t slave, const std::vector<uint8_t> &bytes);

	// An LED channel's level and a coil's drive, 0-255, as VPMU's model has them now
	uint8_t led_level(uint8_t node, uint16_t channel, uint64_t now_ns) const;
	uint8_t coil_level(uint8_t node, uint8_t coil, uint64_t now_ns) const;
	// The coils that are servos by the game's own names, as (node, coil): their level is a setpoint (VPMU's rule)
	std::vector<std::pair<uint8_t, uint8_t>> servos() const;
	// the game's name of an LED channel ("" for one its device table does not list)
	std::string led_name(uint8_t node, uint16_t channel) const;

	// One line for the helper's log: boards, frames, mechanisms as the model has them now
	std::string report(uint64_t now_ns);

private:
	struct impl;
	impl *m;
};
