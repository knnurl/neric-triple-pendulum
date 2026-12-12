/* m7_cart_brake_test.c: PC test of CM7/Core/Src/cart_brake.c, the controlled
 * cart stop. Built and run by run.sh.
 *
 * Cart model: 3 kg through the 36T pulley (72 mm/rev, radius 11.46 mm), a
 * little Coulomb friction, stepped at 1 kHz like the controller tick.
 *   torque path: u in Nm, u_max 0.8  (0.8 Nm -> 69.8 N -> 23.3 m/s^2 -> 323 rev/s^2)
 *   accel path:  u in rev/s^2, u_max 40
 * Checks: the command always opposes the motion and stays inside u_max; the
 * cart stops and the brake hands over; distance and time are printed; a
 * cart something keeps pushing times out at CART_BRAKE_MAX_MS. */
#include <math.h>
#include <stdio.h>
#include "cart_brake.h"

static int g_fail = 0;
#define CHECK(cond, ...) do { if (!(cond)) { g_fail++; printf("FAIL line %d: ", __LINE__); \
                              printf(__VA_ARGS__); printf("\n"); } } while (0)

#define REV_M      0.072
#define RADIUS_M   (REV_M / (2 * 3.14159265358979))
#define MASS_KG    3.0
#define FRICTION   2.0          /* rev/s^2 of Coulomb drag */

/* Returns stop time in ms; *dist_rev distance travelled. push: extra
 * acceleration (rev/s^2) something else applies, to force a timeout. */
static unsigned run(int torque_path, double v0, double push, double *dist_rev, double *v_end)
{
    const float u_max = torque_path ? 0.8f : 40.0f;
    cart_brake_t b;
    CartBrake_Begin(&b);
    double v = v0, x = 0.0;
    for (unsigned ms = 1; ms <= CART_BRAKE_MAX_MS + 5; ms++) {
        bool done;
        float u = CartBrake_Step(&b, (float)v, u_max, &done);
        if (done) { *dist_rev = x; *v_end = v; return ms; }
        CHECK(fabsf(u) <= u_max + 1e-6f, "u %.3f beyond the clamp", u);
        CHECK(u * v <= 1e-9, "u %.3f pushes with v %.3f", u, v);
        double a = torque_path ? (u / RADIUS_M) / MASS_KG / REV_M : u;   /* rev/s^2 */
        a += push - (v > 0 ? FRICTION : v < 0 ? -FRICTION : 0);
        for (int k = 0; k < 10; k++) {                                     /* 0.1 ms substeps */
            double vn = v + a * 1e-4;
            if (push == 0 && (v > 0) != (vn > 0) && v != 0) vn = 0;       /* friction can't reverse it */
            x += 0.5 * (v + vn) * 1e-4; v = vn;
        }
    }
    *dist_rev = x; *v_end = v;
    return 9999;
}

int main(void)
{
    const double v0s[] = { 12.0, -8.0, 2.0, 0.1 };
    for (int path = 1; path >= 0; path--) {
        for (unsigned i = 0; i < sizeof(v0s) / sizeof(v0s[0]); i++) {
            double d, ve;
            unsigned ms = run(path, v0s[i], 0.0, &d, &ve);
            printf("%-6s from %+5.1f rev/s (%+.2f m/s): stopped, handed over after %3u ms, "
                   "travelled %+6.1f mm, end speed %+.3f rev/s\n",
                   path ? "torque" : "accel", v0s[i], v0s[i] * REV_M, ms, d * REV_M * 1000, ve);
            CHECK(ms < CART_BRAKE_MAX_MS, "did not stop in time");
            CHECK(fabs(ve) < CART_BRAKE_STOP_REVS, "end speed %.3f", ve);
        }
    }
    /* Something keeps pushing (a pendulum dragging it, a stuck axis): the
     * brake must give up at CART_BRAKE_MAX_MS and hand over. */
    double d, ve;
    unsigned ms = run(1, 5.0, 400.0, &d, &ve);
    printf("torque from  +5.0 rev/s against a 400 rev/s^2 push: handed over after %u ms\n", ms);
    CHECK(ms == CART_BRAKE_MAX_MS, "timeout at %u ms, expected %u", ms, (unsigned)CART_BRAKE_MAX_MS);

    printf("m7_cart_brake_test: %s (%d failed)\n", g_fail ? "FAIL" : "PASS", g_fail);
    return g_fail ? 1 : 0;
}
