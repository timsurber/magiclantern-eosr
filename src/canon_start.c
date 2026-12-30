/* SPDX-License-Identifier: GPL-2.0-or-later
 * EOS R5 and EOS R6: the way back to Canon when the card is used with another firmware than the one of this build.
 * Taken from R Mod (https://github.com/WhiteAvocad0/r-mod/pull/64, src/r5_221/canon_start.c). Runs from the loaded autoexec.bin
 * on the boot loader's stack, before anything is copied: only code and constants, no variables.
 *
 * Canon's boot loader ends with a hand-over (0xE000B9B0 on R5 2.2.1): it sets the Thumb bit in the start address of the main
 * firmware, stores the address in a word that a literal names, and jumps to it behind a memory barrier. That word tells the
 * second core where to start. The loader has already put the address of autoexec.bin there, so it has to name Canon's
 * firmware again before core 0 jumps to it.
 *
 * The second thing to repair: before it reads the card, the loader copies the programs of the CamIF processors (lens,
 * stabiliser) from ROM to RAM. After reading autoexec.bin it clears the RAM behind the file up to 0x10000000, and two of these
 * programs with it (0x01029000 and 0x010E7000 on R5 2.2.1). Canon's firmware does not copy them again, and the screen stays
 * dark. So the loader's own function has to do it once more, as fixup_boot_memory() does on the right firmware. When that
 * function, the one it calls or the one that tells whether the copy is done is not exactly the known one, nothing of the
 * loader is called and Canon does not start.
 *
 * Seen on a camera only on an EOS R5 2.2.1. For the EOS R6 the code was only compared on a PC, with the loader of 1.9.0. */
#include "canon_start.h"

#define STR(x) STRx(x)
#define STRx(x) #x

_Static_assert(sizeof(unsigned) == 4 && sizeof(unsigned short) == 2, "ROM words are u32, Thumb units are u16");

/* Thumb encodings from the Arm architecture manual; the registers and the literal's distance are read from the code */
#define ADD_W_IMM 0xF100u /* add.w Rd, Rn, #imm: Rn in bits 3:0; second unit: Rd in bits 11:8, imm in bits 7:0 */
#define LDR_LITERAL 0x4800u /* ldr Rt, [pc, #imm]: Rt in bits 10:8, imm / 4 in bits 7:0 */
#define STR_IMM 0x6000u /* str Rt, [Rn, #0]: Rn in bits 5:3, Rt in bits 2:0 */
#define DMB_SY 0xF3BF8F5Fu
#define BX 0x4700u /* bx Rm: Rm in bits 6:3 */
#define HAND_OVER_UNITS 7u
#define SLOT_REGION 0x40000u /* the slot must lie in the same 256 KiB of on-chip memory as on 2.2.1 */
#define CAMIF_POLLS 1000000u /* far more than it needs; Canon's own start waits without a limit */
#define CRC32_POLYNOMIAL 0xEDB88320u /* of the CRC-32 in zip files, lowest bit first */

/* Is this the hand-over? 1: at code an address gets its Thumb bit, is stored through a literal and jumped to behind a barrier.
 * The registers are free (address, pointer), but all instructions have to use the same ones: add.w address, address, #1;
 * ldr pointer, [pc, #..]; str address, [pointer]; dmb sy; bx address. */
static unsigned hands_over(const volatile unsigned short *code)
{
    const unsigned address = code[0] & 15u, pointer = code[2] >> 8 & 7u;

    return address < 8u && pointer != address && code[0] == (ADD_W_IMM | address) && code[1] == (address << 8 | 1u) &&
           (code[2] & 0xF800u) == LDR_LITERAL && code[3] == (STR_IMM | pointer << 3 | address) &&
           code[4] == DMB_SY >> 16 && code[5] == (DMB_SY & 0xFFFFu) && code[6] == (BX | address << 3);
}

/* Looks through the whole loader for the hand-over and reads from it where the start address for the second core is kept. */
unsigned canon_start_slot(const volatile unsigned short *loader, unsigned bytes, unsigned main_start,
                                     unsigned known_slot)
{
    const unsigned units = bytes / 2u;
    unsigned slot = 0u, hits = 0u, names_main = 0u;

    for (unsigned i = 0u; i + 2u <= units; i++) {
        unsigned literal;

        /* One more sign that this is the known kind of loader: the address of Canon's main program stands somewhere in it, as a
         * word at a multiple of 4. It does not prove that the hand-over uses this word. */
        if (!(i & 1u) && (loader[i] | (unsigned)loader[i + 1u] << 16) == main_start)
            names_main = 1u;
        if (i + HAND_OVER_UNITS > units || !hands_over(loader + i))
            continue;
        /* The word that the load instruction of the hand-over reads is the address of the slot. */
        literal = ((i + 4u) & ~1u) + (loader[i + 2u] & 0xFFu) * 2u; /* Align(pc, 4) + imm; pc is two units ahead */
        if (literal + 2u > units)
            continue;
        slot = loader[literal] | (unsigned)loader[literal + 1u] << 16;
        hits++;
    }
    /* Exactly one place, or nobody knows which one is right. */
    if (hits != 1u || !names_main || (slot & 3u) || (slot ^ known_slot) / SLOT_REGION)
        return 0u;
    return slot;
}

/* CRC-32 (as zlib) over the pieces of a function that would start at code */
static unsigned part_crc(const volatile unsigned short *code, const struct canon_start_part *part)
{
    unsigned crc = ~0u;

    for (unsigned piece = 0u; piece < 3u; piece++)
        for (unsigned i = part->from[piece] / 2u; i < part->to[piece] / 2u; i++) {
            crc ^= code[i];
            for (unsigned bit = 0u; bit < 16u; bit++)
                crc = crc >> 1 ^ (crc & 1u ? CRC32_POLYNOMIAL : 0u);
        }
    return ~crc;
}

/* Looks for the one place in the loader where this function stands. The sum of its first piece moves along with the place: one
 * unit is added in front, one taken away behind. So the slow CRC-32 is made only where the sum fits already; at every place
 * of the loader it would delay the start. */
unsigned canon_start_find(const volatile unsigned short *loader, unsigned bytes,
                                     const struct canon_start_part *part)
{
    const unsigned units = bytes / 2u, needs = part->to[2] / 2u, first = part->to[0] / 2u;
    unsigned place = 0u, hits = 0u, sum = 0u;

    for (unsigned i = 0u; i < first && needs <= units; i++)
        sum += loader[i];
    for (unsigned i = 0u; i + needs <= units; i++) {
        if (i)
            sum += (unsigned)loader[i + first - 1u] - loader[i - 1u];
        /* The CRC-32 decides. The place modulo 4 has to fit too, or the same instructions would load other words. */
        if (sum != part->sum || (i * 2u & 3u) != part->rest || part_crc(loader + i, part) != part->crc)
            continue;
        place = i * 2u;
        hits++;
    }
    /* Found twice is as bad as not found: calling the wrong one would run unknown code. */
    return hits == 1u ? place : 0u;
}

/* Where the bl at this place leads, from the start of the loader (before the loader: a very large number), or 0: no bl.
 * Arm architecture manual, BL, encoding T1: 11110 S imm10, then 11 J1 1 J2 imm11. The distance is counted from 4 bytes behind the
 * bl, in units of 2 bytes: S, I1, I2, imm10, imm11 from the highest bit down, with I1 = not(J1 xor S) and I2 = not(J2 xor S). */
static unsigned call_target(const volatile unsigned short *loader, unsigned place)
{
    const unsigned high = loader[place / 2u], low = loader[place / 2u + 1u], sign = high >> 10 & 1u;
    const unsigned bit23 = (low >> 13 & 1u) ^ sign ^ 1u, bit22 = (low >> 11 & 1u) ^ sign ^ 1u;

    if ((high & 0xF800u) != 0xF000u || (low & 0xD000u) != 0xD000u)
        return 0u;
    return place + 4u +
           ((0u - sign) << 24 | bit23 << 23 | bit22 << 22 | (high & 0x3FFu) << 12 | (low & 0x7FFu) << 1);
}

/* The place of CamIF_Prepare in the loader, or 0. It will be called, so three things have to be the known ones: the function
 * itself, the target of its one call, and the word with an address that this second function reads. What the second function
 * calls in turn is not compared. */
unsigned canon_start_find_prepare(const volatile unsigned short *loader, unsigned bytes, unsigned base,
                                             const struct canon_start_known *known)
{
    const unsigned place = canon_start_find(loader, bytes, &known->prepare);
    const unsigned target = place ? call_target(loader, place + known->prepare.to[0]) : 0u;
    const unsigned called = target - 4u, word = (called + known->own_word) / 2u;

    /* First make sure that all that is read below lies inside the loader. */
    if (target < 4u || target >= bytes || called + known->own_word + 4u > bytes)
        return 0u;
    if ((loader[word] | (unsigned)loader[word + 1u] << 16) != base + called + 1u)
        return 0u;
    /* It has to be exactly one of the known ones. */
    for (unsigned i = 0u; i < CANON_START_CALLED; i++)
        if ((called & 3u) == known->called[i].rest && part_crc(loader + called / 2u, &known->called[i]) == known->called[i].crc)
            return place;
    return 0u;
}

/* Starts the copy and waits for its end. The wait for the status has a limit, because a status that never changes would
 * otherwise stop the camera here for ever. prepare itself waits inside the loader without a limit, as in every normal start. */
unsigned canon_start_load_camif(void (*prepare)(void), unsigned (*status)(void), unsigned polls)
{
    prepare();
    for (; polls; polls--)
        if (!status()) /* 1: still copying, 0xFFFFFFFF: fault */
            return 1u;
    return 0u;
}

/* The order matters: first everything is looked up and compared, and only when nothing is missing the loader's functions are
 * called. A camera with an unknown loader is left as it is. */
unsigned canon_start_decide(const struct canon_start_camera *camera, const struct canon_start_known *known,
                                       unsigned (*word)(unsigned address),
                                       unsigned (*load)(unsigned prepare, unsigned status))
{
    const unsigned slot = canon_start_slot(camera->loader, camera->bytes, camera->main_start, camera->known_slot);
    unsigned prepare, status;

    /* Still the address of autoexec.bin in it? If not, it belongs to a hand-over that this loader does not use. */
    if (!slot || word(slot) != camera->file + 1u)
        return 0u;
    prepare = canon_start_find_prepare(camera->loader, camera->bytes, camera->base, known);
    status = prepare ? canon_start_find(camera->loader, camera->bytes, &known->status) : 0u;
    /* Without the two programs the screen stays dark, and lens and sensor hardware would be started only half: stop. */
    if (!status)
        return 0u;
    /* Not ready in time: Canon starts all the same. Its own start waits for the same copy without a limit (0xE0100800 on
     * 2.2.1), so a copy that is only slow still comes right there. */
    (void)load(camera->base + prepare + 1u, camera->base + status + 1u);
    return slot;
}

/* What is known from R5 2.2.1 (canon_camif_start and canon_camif_status in stubs.S; the called function: 0xE000CF78). Left
 * out of the check sums: the distance of the one call, and what stands between the code and its words. */
const struct canon_start_known canon_start_known = {
    .prepare = { /* 0xE0005B78; the call stands at 0x60, code goes on to 0x6E, the words it loads are at 0x80 to 0x94 */
        .sum = 0x00178780u, .crc = 0x01E5D12Eu, .from = {0x00u, 0x64u, 0x80u}, .to = {0x60u, 0x6Eu, 0x94u}, .rest = 0u},
    /* The function that CamIF_Prepare calls, from the empty function 4 bytes before it; one piece, the two others are empty. */
    .called = {{ /* EOS R5: 0xE000CF74 */
        .sum = 0x00240113u, .crc = 0xAE309C5Au, .from = {0x00u, 0x7Cu, 0x7Cu}, .to = {0x7Cu, 0x7Cu, 0x7Cu}, .rest = 0u},
               { /* EOS R6: 0xE000CAA4 (firmware 1.9.0). Only the distances of its six calls differ, all by the same number. */
        .sum = 0x0023EE68u, .crc = 0x855BC2D7u, .from = {0x00u, 0x7Cu, 0x7Cu}, .to = {0x7Cu, 0x7Cu, 0x7Cu}, .rest = 0u}},
    .status = { /* 0xE000D076; code to 0x1C, a word it loads at 0x22, the third piece is empty */
        .sum = 0x0005FD3Au, .crc = 0x653CE3A2u, .from = {0x00u, 0x22u, 0x26u}, .to = {0x1Cu, 0x26u, 0x26u}, .rest = 2u},
    .own_word = 0x120u,
};

#ifdef __arm__
/* The part that only the camera can do; the tests have functions of their own for it. */
#define ROM_BASE 0xE0000000u
#define KNOWN_SLOT 0xDFFC4FA0u /* the word for the second core on 2.2.1, as in reboot.c */

extern char _start[]; /* reboot.c: the first byte of autoexec.bin */

/* Reads a word of RAM. */
static unsigned word_at(unsigned address)
{
    return *(const volatile unsigned *)address;
}

/* Calls the two functions of the loader. Their addresses have the Thumb bit already. */
static unsigned load_camif(unsigned prepare, unsigned status)
{
    return canon_start_load_camif((void (*)(void))prepare, (unsigned (*)(void))status, CAMIF_POLLS);
}

/* The slot for Canon's start address, or 0 when Canon must not be started. The loader is all of the ROM in front of Canon's
 * main program. */
static unsigned __attribute__((used)) canon_start_prepare(void)
{
    const struct canon_start_camera camera = {(const volatile unsigned short *)ROM_BASE,
                                              MAIN_FIRMWARE_ADDR - ROM_BASE,
                                              ROM_BASE,
                                              MAIN_FIRMWARE_ADDR,
                                              KNOWN_SLOT,
                                              (unsigned)_start};

    return canon_start_decide(&camera, &canon_start_known, word_at, load_camif);
}

/* C code needs the stack at a multiple of 8; nothing says that the boot loader left it so.
 * Then the boot loader's own hand-over: Canon's start address into the slot, a barrier, the jump (+ 1: the Thumb bit). Without
 * the barrier the second core could see a later write of Canon's code before the new address, and run autoexec.bin again. */
void __attribute__((naked)) canon_start_run(void)
{
    asm("push {r4, lr}\n"
        "mov  r4, sp\n"
        "bic  r0, r4, #7\n"
        "mov  sp, r0\n"
        "bl   canon_start_prepare\n"
        "mov  sp, r4\n"
        "cbz  r0, 1f\n"
        "ldr  r1, =" STR(MAIN_FIRMWARE_ADDR) " + 1\n"
        "str  r1, [r0]\n"
        "dmb  sy\n"
        "bx   r1\n"
        "1:\n"
        "pop  {r4, pc}\n"
        ".ltorg\n");
}
#endif
