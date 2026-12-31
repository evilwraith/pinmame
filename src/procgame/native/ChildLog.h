// license:BSD-3-Clause

// What a game's own process prints, written to a log file without the game ever waiting for the drive.
//
// The log lies in the table's folder, on a cabinet a USB drive that can take seconds for one line while something else
// uses it. A game that has the file as its output prints from the thread that plays, and stands still for as long. So
// its output is a pipe: one thread here only empties the pipe, another writes the file, and only that one waits. What a
// game printed before it ended, crashed or was killed is in the pipe or here, and reaches the file.
// The way is that of VPMU's game_log (src/proc/proc_log.h, VPMU 1.4.7); the code is not.
//
//    const int out = log.Open(path);              // -1: no log, the game keeps the output it would have had
//    fork: in the child dup2(out, 1), dup2(out, 2), exec (out itself closes there)
//    log.Started();                               // in the parent, after the fork, also when it failed
//    ...
//    log.Close();                                 // once the game has ended: the rest is written, nothing after it
//
// Open, Started and Close are called from one thread at a time. Close first and a game that still runs gets EPIPE, and
// with it SIGPIPE if it does not ignore that, at its next line.
#pragma once

#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>

namespace GameHost::native {

class ChildLog final
{
public:
   // What may wait for the drive. Past it the older half goes, for a log's last lines are the ones that tell, and the
   // file says how much is left out
   static constexpr size_t kMostWaiting = 4u << 20;

   ChildLog() = default;
   ~ChildLog() { Close(); }
   ChildLog(const ChildLog&) = delete;
   ChildLog& operator=(const ChildLog&) = delete;

   int Open(const std::string& path); // the file starts empty
   void Started();
   void Close();

   uint64_t LeftOut() const { return m_leftOutTotal; } // bytes, since Open

private:
   void Read();
   void Write();
   void Take(const char* data, size_t n);
   void ToFile(const char* data, size_t n);

   int m_file = -1;
   int m_from = -1; // the pipe: our end, the game's
   int m_to = -1;
   int m_end = -1; // an eventfd: the game has ended, stop when the pipe is empty
   std::atomic<bool> m_ended { false }; // the same
   std::thread m_reader;
   std::thread m_writer;

   std::mutex m_mutex; // what follows
   std::condition_variable m_more;
   std::string m_waiting;
   uint64_t m_leftOut = 0; // bytes, in front of what waits
   bool m_ending = false;

   std::atomic<uint64_t> m_leftOutTotal { 0 };
};

}
