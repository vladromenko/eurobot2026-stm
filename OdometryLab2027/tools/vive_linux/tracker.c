#include <stdio.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include <survive_api.h>

// Keep library messages on stderr and write only tracker samples to stdout.
int main(int argc, char **argv) {
    FILE *out = fdopen(dup(STDOUT_FILENO), "w");
    if (!out || dup2(STDERR_FILENO, STDOUT_FILENO) < 0) return 1;
    setvbuf(out, NULL, _IOLBF, 0);
    SurviveSimpleContext *ctx = survive_simple_init(argc, argv);
    if (!ctx) return 1;
    const char *device = getenv("VIVE_DEVICE");
    if (!device) device = "T20";
    int csv = !isatty(fileno(out));
    if (csv) fprintf(out, "host_monotonic_s,event_s,device,x_m,y_m,z_m,q0,q1,q2,q3\n");
    else fprintf(out, "Waiting for %s. Check green LED and line of sight to bases. Ctrl+C to stop.\n", device);
    survive_simple_start_thread(ctx);
    double last_print = -1;
    SurviveSimpleEvent event = {0};
    while (survive_simple_wait_for_event(ctx, &event) != SurviveSimpleEventType_Shutdown) {
        if (event.event_type != SurviveSimpleEventType_PoseUpdateEvent) continue;
        const SurviveSimplePoseUpdatedEvent *p = survive_simple_get_pose_updated_event(&event);
        const char *name = survive_simple_object_name(p->object);
        if (!name || strcmp(name, device) != 0) continue;
        struct timespec t;
        clock_gettime(CLOCK_MONOTONIC, &t);
        double now = t.tv_sec + t.tv_nsec * 1e-9;
        const FLT *x = p->pose.Pos, *q = p->pose.Rot;
        if (csv) {
            fprintf(out, "%.9f,%.9f,%s,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f\n",
                now, (double)p->time, name, x[0], x[1], x[2], q[0], q[1], q[2], q[3]);
        } else if (now - last_print >= 0.2) {
            fprintf(out, "%s  t=%8.3f s  X=%8.1f  Y=%8.1f  Z=%8.1f mm\n",
                name, (double)p->time, 1000*x[0], 1000*x[1], 1000*x[2]);
            last_print = now;
        }
    }
    survive_simple_close(ctx);
    fclose(out);
    return 0;
}
