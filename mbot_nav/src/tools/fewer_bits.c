/* LD_PRELOAD for apriltag_node. apriltag_ros always asks the AprilTag library to correct up to 2 wrong bits; for tagCustom48h12 (42,211 codes)
 * that table takes 4.5 GB. This limits it to APRILTAG_BITS (default 0). With max_hamming: 0 the results are the same: the node drops corrected tags anyway.
 *   gcc -O2 -shared -fPIC fewer_bits.c -o libfewer_bits.so -ldl */
#define _GNU_SOURCE
#include <dlfcn.h>
#include <stdio.h>
#include <stdlib.h>
void apriltag_detector_add_family_bits(void *td, void *fam, int bits) {
    void (*real)(void *, void *, int) = (void (*)(void *, void *, int))dlsym(RTLD_NEXT, "apriltag_detector_add_family_bits");
    void *lib = real ? NULL : dlopen("libapriltag.so.3", RTLD_LAZY | RTLD_NOLOAD);      /* apriltag_node loads it privately: RTLD_NEXT cannot see it */
    if (lib) real = (void (*)(void *, void *, int))dlsym(lib, "apriltag_detector_add_family_bits");
    if (!real) { fprintf(stderr, "[fewer_bits] AprilTag library not found\n"); abort(); }
    const char *e = getenv("APRILTAG_BITS"); int want = e ? atoi(e) : 0;
    fprintf(stderr, "[fewer_bits] error correction %d -> %d bits\n", bits, bits < want ? bits : want);
    real(td, fam, bits < want ? bits : want);
}
