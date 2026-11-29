// rusage <pid>...: for each process "<pid> <instructions> <cycles> <user ns> <system ns>", or "<pid> gone".
//
// Instructions retired and cycles come from proc_pid_rusage (RUSAGE_INFO_V6): unlike CPU time, the instructions do not
// depend on the core a thread ran on (an efficiency or a performance core) or on its clock, so an A/B compares them.
#include <libproc.h>
#include <mach/mach_time.h>
#include <stdio.h>
#include <stdlib.h>
#include <sys/resource.h>

int main(int argc, char **argv)
{
  mach_timebase_info_data_t timebase;
  mach_timebase_info(&timebase);
  for (int i = 1; i < argc; i++) {
    const int pid = atoi(argv[i]);
    struct rusage_info_v6 info;
    if (proc_pid_rusage(pid, RUSAGE_INFO_V6, (rusage_info_t *)&info) != 0) {
      printf("%d gone\n", pid);
      continue;
    }
    printf("%d %llu %llu %llu %llu\n", pid, info.ri_instructions, info.ri_cycles,
           info.ri_user_time * timebase.numer / timebase.denom, info.ri_system_time * timebase.numer / timebase.denom);
  }
  return 0;
}
