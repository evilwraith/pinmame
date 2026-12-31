// license:BSD-3-Clause

#include "ChildLog.h"

#include <cerrno>
#include <chrono>

#include <fcntl.h>
#include <poll.h>
#include <sys/eventfd.h>
#include <unistd.h>

namespace GameHost::native {

using namespace std::chrono_literals;

// Lines that come together go to the drive together, unless they are many
static constexpr auto kGather = 250ms;
static constexpr size_t kMany = 1u << 16;

static void CloseFd(int& fd)
{
   if (fd >= 0)
      close(fd);
   fd = -1;
}

// Not 0, 1 or 2, should one of those be free here: dup2() of a descriptor to itself would leave it closing at the exec
static int AboveStandard(int fd)
{
   if (fd < 0 || fd > 2)
      return fd;
   const int moved = fcntl(fd, F_DUPFD_CLOEXEC, 3);
   close(fd);
   return moved;
}

int ChildLog::Open(const std::string& path)
{
   Close();
   m_file = AboveStandard(open(path.c_str(), O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644));
   int fds[2] = { -1, -1 };
   if (m_file >= 0 && pipe2(fds, O_CLOEXEC) == 0) {
      m_from = AboveStandard(fds[0]);
      m_to = AboveStandard(fds[1]);
      m_end = AboveStandard(eventfd(0, EFD_CLOEXEC));
   }
   // Our end alone must not block: the two ends of a pipe have flags of their own
   if (m_from < 0 || m_to < 0 || m_end < 0 || fcntl(m_from, F_SETFL, O_NONBLOCK) != 0) {
      CloseFd(m_file);
      CloseFd(m_from);
      CloseFd(m_to);
      CloseFd(m_end);
      return -1;
   }
   m_waiting.clear();
   m_leftOut = 0;
   m_leftOutTotal = 0;
   m_ending = false;
   m_ended = false;
   m_writer = std::thread(&ChildLog::Write, this);
   m_reader = std::thread(&ChildLog::Read, this);
   return m_to;
}

void ChildLog::Started()
{
   CloseFd(m_to); // or the pipe would never end
}

void ChildLog::Close()
{
   CloseFd(m_to);
   if (m_reader.joinable()) {
      // The pipe ends with the last process that has it. One the game left behind is not waited for
      m_ended = true;
      const uint64_t one = 1;
      while (write(m_end, &one, sizeof(one)) < 0 && errno == EINTR) { }
      m_reader.join();
   }
   if (m_writer.joinable()) {
      {
         const std::lock_guard lock(m_mutex);
         m_ending = true;
      }
      m_more.notify_one();
      m_writer.join();
   }
   CloseFd(m_from);
   CloseFd(m_end);
   CloseFd(m_file);
}

// The reader's thread. Nothing in it may wait for anything but the pipe
void ChildLog::Read()
{
   char buf[1 << 14];
   bool ended = false;
   size_t after = 0; // one left behind that prints without end is not listened to for ever
   for (;;) {
      const ssize_t n = read(m_from, buf, sizeof(buf));
      if (n > 0) {
         Take(buf, static_cast<size_t>(n));
         if (m_ended && (after += static_cast<size_t>(n)) > kMostWaiting)
            return;
         continue;
      }
      if (n == 0) // no process has the other end any more
         return;
      if (errno == EINTR)
         continue;
      if (errno != EAGAIN || ended)
         return;
      pollfd fds[2] = { { m_from, POLLIN, 0 }, { m_end, POLLIN, 0 } };
      if (poll(fds, 2, -1) < 0 && errno != EINTR)
         return;
      ended = fds[1].revents != 0; // once more, for what came before it
   }
}

void ChildLog::Take(const char* data, size_t n)
{
   {
      const std::lock_guard lock(m_mutex);
      if (m_waiting.size() + n > kMostWaiting) {
         const size_t line = m_waiting.find('\n', kMostWaiting / 2);
         const size_t gone = line == std::string::npos ? m_waiting.size() : line + 1;
         m_waiting.erase(0, gone);
         m_leftOut += gone;
         m_leftOutTotal += gone;
      }
      m_waiting.append(data, n);
   }
   m_more.notify_one();
}

// The writer's thread: the only one that waits for the drive
void ChildLog::Write()
{
   std::string now;
   bool midLine = false; // what is written ends within a line, whose rest may be left out
   std::unique_lock lock(m_mutex);
   for (;;) {
      m_more.wait(lock, [this] { return !m_waiting.empty() || m_ending; });
      m_more.wait_for(lock, kGather, [this] { return m_waiting.size() >= kMany || m_ending; });
      if (m_waiting.empty())
         return; // the end, and nothing left
      now.clear();
      now.swap(m_waiting);
      const uint64_t leftOut = m_leftOut;
      m_leftOut = 0;
      lock.unlock();
      if (leftOut != 0) {
         const std::string gap = std::string(midLine ? "\n" : "") + "[GameHost: the drive did not keep up, " + std::to_string(leftOut) + " bytes of the log are left out here]\n";
         ToFile(gap.data(), gap.size());
      }
      ToFile(now.data(), now.size());
      midLine = now.back() != '\n';
      lock.lock();
   }
}

void ChildLog::ToFile(const char* data, size_t n)
{
   while (n > 0) {
      const ssize_t done = write(m_file, data, n);
      if (done < 0 && errno == EINTR)
         continue;
      if (done <= 0)
         return; // a full drive: the game goes on without its log
      data += done;
      n -= static_cast<size_t>(done);
   }
}

}
