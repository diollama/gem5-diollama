/*
 * Copyright (c) 2026 Jung Youngshin
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are
 * met: redistributions of source code must retain the above copyright
 * notice, this list of conditions and the following disclaimer;
 * redistributions in binary form must reproduce the above copyright
 * notice, this list of conditions and the following disclaimer in the
 * documentation and/or other materials provided with the distribution;
 * neither the name of the copyright holders nor the names of its
 * contributors may be used to endorse or promote products derived from
 * this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR
 * A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT
 * OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
 * SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT
 * LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
 * DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY
 * THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

#include "cpu/pred/rocket_btb.hh"

#include "base/intmath.hh"
#include "base/logging.hh"
#include "base/trace.hh"
#include "debug/BTB.hh"

namespace gem5::branch_prediction
{

RocketBTB::RocketBTB(const RocketBTBParams &p) : BranchTargetBuffer(p)
{
    fatal_if(p.numEntries != Ways || p.associativity != Ways ||
             p.numThreads != 1, "RocketBTB requires one 28-way set per core");
}

void
RocketBTB::memInvalidate()
{
    DPRINTF(BTB, "Rocket invalidate mask=%#x\n", active.to_ulong());
    active.reset();
}

void
RocketBTB::restart()
{
    entries = {};
    active.reset();
    pages = {};
    pageValid.reset();
    nextPage = plru = 0;
    s1Touch = registeredTouch = ~0U;
    scans.clear();
    redirect = MaxAddr;
    readWay = Ways;
    readTarget.reset();
}

unsigned
RocketBTB::findPage(Addr pc) const
{
    for (unsigned i = 0; i < Pages; ++i) {
        if (pageValid[i] && pages[i] == (pc & ~PageMask))
            return i;
    }
    return Pages;
}

RocketBTB::Matches
RocketBTB::match(Addr packet) const
{
    // Low-tag CAM precedes page qualification even for a killed S1.
    const Addr tag = packet & PageMask & ~Addr(3);
    Matches result;
    for (unsigned i = 0; i < Ways; ++i) {
        if (active[i] && entries[i].tag == tag) {
            result.mask.set(i);
            result.way = i;
        }
    }
    return result;
}

unsigned
RocketBTB::findWay(Addr last, bool checkSlot)
{
    auto [matches, way] = match(last);
    if (matches.count() > 1) {
        DPRINTF(BTB, "Rocket invalidate mask=%#x\n", matches.to_ulong());
        active &= ~matches;
        return Ways;
    }
    if (way == Ways || entries[way].page != findPage(last))
        return Ways;
    if (checkSlot && entries[way].slot != ((last >> 1) & 1)) {
        if (last & 2)
            memInvalidate();
        return Ways;
    }
    return way;
}

unsigned
RocketBTB::nextPacketWay(Addr packet)
{
    return findWay(packet, false);
}

bool
RocketBTB::packetHit(Addr packet) const
{
    // Inspect the packet response without performing a second slot
    // lookup (or invalidating a valid branch in the other halfword).
    const auto [matches, way] = match(packet);
    return matches.count() == 1 && entries[way].page == findPage(packet);
}

Addr
RocketBTB::unknownTarget(Addr s1, unsigned way, bool taken)
{
    // The killed packet never enters S2, but its registered taken
    // response supplies predicted_npc and can still touch replacement.
    scans.back().unknown = true;
    if (way == Ways || !taken)
        return s1 + 4;
    replace(way);
    const auto &entry = entries[way];
    return pages[entry.targetPage] | entry.offset;
}

// Replacement.scala PseudoLRU. The low subtree is a power of two;
// the 28-way root splits into 16 and 12, not two 14-way halves.
unsigned
RocketBTB::replace(unsigned touch)
{
    unsigned way = 0, offset = 0;
    for (unsigned size = Ways; size > 1; ) {
        const unsigned half = 1U << (ceilLog2(size) - 1);
        const unsigned bit = 1U << (offset + size - 2);
        const bool high = touch == ~0U ? (plru & bit) : (touch & half);
        if (touch != ~0U)
            plru = high ? plru & ~bit : plru | bit;
        if (high) {
            way += half;
            offset += half - 1;
            size -= half;
        } else {
            size = half;
        }
    }
    return way;
}

bool
RocketBTB::valid(ThreadID tid, Addr pc)
{
    return findWay(pc) != Ways;
}

const StaticInstPtr
RocketBTB::getInst(ThreadID tid, Addr pc)
{
    // A metadata probe is not the hardware read that clears duplicates.
    if (!packetHit(pc))
        return nullptr;
    const auto way = findWay(pc);
    return way == Ways ? nullptr : entries[way].inst;
}

const BTBLookupResult
RocketBTB::lookup(ThreadID tid, Addr pc, BranchType type)
{
    unsigned way;
    return predict(pc, type, true, way);
}

const BTBLookupResult
RocketBTB::predict(Addr last, BranchType type, bool taken, unsigned &way,
                   bool compressed, bool s1)
{
    stats.lookups[type]++;
    const bool overlap = (last & ~Addr(3)) == redirect;
    redirect = MaxAddr;
    way = readWay;
    if (!overlap) {
        // BTB.scala:288-300. The current response is combinational;
        // clearing all duplicate tags only affects the next lookup.
        // OHToUInt can yield 28..31, so never index entries by it.
        const auto [matches, hit] = match(last);
        way = hit;
        if (matches.count() > 1) {
            unsigned index = 0, page = 0, targetPage = 0, slot = 0;
            Addr offset = 0;
            for (unsigned i = 0; i < Ways; ++i) {
                if (!matches[i])
                    continue;
                const auto &entry = entries[i];
                index |= i;
                page |= entry.page + 1;
                targetPage |= entry.targetPage;
                offset |= entry.offset;
                slot |= entry.slot;
            }
            DPRINTF(BTB, "Rocket invalidate mask=%#x\n", matches.to_ulong());
            active &= ~matches;
            if (page <= Pages && page == findPage(last) + 1 &&
                slot == ((last >> 1) & 1) && targetPage < Pages) {
                if (taken)
                    replace(index);
                set(readTarget, *entries[way].target);
                readTarget->set(pages[targetPage] | offset);
                way = index;
                return BTBLookupResult(readTarget.get(), latency);
            }
            way = Ways;
        } else if (way < Ways && entries[way].page != findPage(last)) {
            way = Ways;
        }
    }
    // A redirect to a compressed upper instruction masks the low
    // slot. It is not a BTB hit in the middle of a 32-bit instruction.
    if (!overlap && way < Ways && entries[way].slot != ((last >> 1) & 1)) {
        if (!compressed && (last & 2))
            memInvalidate();
        way = Ways;
    }
    if (way == Ways) {
        stats.misses[type]++;
        return {};
    }
    if (taken && s1)
        s1Touch = way;
    else if (taken)
        replace(way);
    if (overlap)
        return BTBLookupResult(readTarget.get(), latency);
    auto &entry = entries[way];
    const Addr target = pages[entry.targetPage] | entry.offset;
    if (target != entry.target->instAddr())
        entry.target->set(target);
    return BTBLookupResult(entry.target.get(), latency);
}

void
RocketBTB::endPacketCycle()
{
    // Read in S1, register at this edge, touch at the following edge.
    // The S2/decoded path already operates at that later stage.
    if (registeredTouch != ~0U) {
        replace(registeredTouch);
        DPRINTF(BTB, "Rocket registered way=%u plru=%#x\n",
                registeredTouch, plru);
    }
    registeredTouch = s1Touch;
    s1Touch = ~0U;
}

void
RocketBTB::latchRead(Addr dest)
{
    redirect = dest & ~Addr(3);
    readWay = Ways;
    const unsigned page = findPage(dest);
    const auto matches = match(dest).mask;
    for (unsigned i = 0; i < Ways; ++i) {
        const auto &entry = entries[i];
        if (matches[i] && entry.page == page) {
            readWay = i;
            set(readTarget, *entry.target);
            readTarget->set(pages[entry.targetPage] | entry.offset);
            break;
        }
    }
}

void
RocketBTB::begin(uint64_t sn)
{
    auto &scan = scans.emplace_back();
    scan.sn = sn;
    scan.priorPlru = plru;
    scan.priorActive = active;
    scan.priorPages = pages;
    scan.priorValid = pageValid;
    scan.priorNext = nextPage;
}

void
RocketBTB::finish(uint64_t sn)
{
    assert(!scans.empty() && scans.front().sn == sn);
    scans.pop_front();
}

void
RocketBTB::restore(Scan &scan)
{
    plru = scan.priorPlru;
    active = scan.priorActive;
    if (scan.victim != Ways) {
        pages = scan.priorPages;
        pageValid = scan.priorValid;
        nextPage = scan.priorNext;
        entries[scan.victim] = std::move(scan.displaced);
        DPRINTF(BTB, "Rocket cancel sn=%llu way=%u plru=%#x\n",
                scan.sn, scan.victim, plru);
    }
}

void
RocketBTB::killedRead(uint64_t sn, Addr packet, bool direction)
{
    // Frontend drops this S1 packet before S2. BTB.scala still
    // registers the response. Do not create a speculative branch,
    // change the RAS, or advance history for it.
    const auto [matches, way] = match(packet);
    if (matches.count() != 1 || entries[way].page != findPage(packet) ||
        (!direction && entries[way].inst &&
         entries[way].inst->isCondCtrl()))
        return;
    for (auto it = scans.rbegin(); it != scans.rend(); ++it) {
        if (it->sn == sn) {
            it->killedWay = way;
            break;
        }
    }
}

void
RocketBTB::resolve(uint64_t sn, const PCStateBase &target, bool taken)
{
    redirect = MaxAddr;
    auto branch = scans.rbegin();
    while (branch != scans.rend() && branch->sn > sn)
        ++branch;
    if (branch == scans.rend() || branch->sn != sn)
        return;

    // A cold S2 redirect consumes an extra packet. A redirect learned
    // in S1 does not. MEM correction wins over the simultaneous S2 scan
    // only when MEM actually owns the BTB port (RocketCore.scala:934).
    uint64_t age = 0;
    auto previous = branch;
    bool wrongPath = false;
    bool portBusy = taken;
    for (auto i = branch; i != scans.rbegin(); ) {
        --i;
        age += i->sn - previous->sn + (previous->victim != Ways);
        wrongPath |= previous->unknown;
        i->keep = !wrongPath && age <= 2;
        i->collision = age == 2;
        portBusy |= i->collision && i->keep && i->victim != Ways;
        // wrong_path disables the frontend scanner, not BTB.scala's
        // registered S1 response. An earlier taken hit still touches
        // PLRU. On the write edge the single port gives updates priority.
        i->keepResponse = age <= 2 || (age == 3 && !portBusy);
        i->resolved = true;
        previous = i;
    }
    for (auto i = scans.rbegin(); i != branch; ++i) {
        if (!i->keep) {
            if (i->keepResponse && i->victim == Ways)
                break;
            restore(*i);
            continue;
        }
        if (i->victim != Ways && i->collision) {
            auto inst = entries[i->victim].inst;
            restore(*i);
            if (!taken) {
                DPRINTF(BTB, "Rocket redirected scan sn=%llu\n", i->sn);
                install(i->last, target, getBranchType(inst), inst, Ways);
            }
        }
        break;
    }
    // Restore younger snapshots first. The single update port has
    // priority over the registered taken response (BTB.scala:259-261).
    if (!portBusy && branch->killedWay != Ways) {
        replace(branch->killedWay);
        DPRINTF(BTB, "Rocket killed S1 sn=%llu way=%u plru=%#x\n",
                sn, branch->killedWay, plru);
    }
}

bool
RocketBTB::discard(uint64_t sn)
{
    assert(!scans.empty() && scans.back().sn == sn);
    auto &scan = scans.back();
    const bool keep = scan.keep;
    if (!scan.resolved) {
        redirect = MaxAddr;
        restore(scan);
    }
    scans.pop_back();
    return keep;
}

void
RocketBTB::update(ThreadID tid, Addr pc, const PCStateBase &target,
                  BranchType type, StaticInstPtr inst)
{
    const Addr last = inst ? pc + inst->size() - 2 : pc;
    install(last, target, type, inst, findWay(last));
}

void
RocketBTB::install(Addr last, const PCStateBase &target, BranchType type,
                   StaticInstPtr inst, unsigned way, bool scan, uint64_t clearSn)
{
    // The update port wins over a coincident registered response.
    registeredTouch = ~0U;
    stats.updates[type]++;
    const Addr dest = target.instAddr();
    latchRead(dest);
    unsigned src = findPage(last), dst = findPage(dest);
    unsigned allocated = 0;
    if (src == Pages) {
        src = dst == Pages ? nextPage : (dst + 1) % Pages;
        pages[src] = last & ~PageMask;
        pageValid.set(src);
        ++allocated;
    }
    if (dst == Pages) {
        if (pages[src] == (dest & ~PageMask)) {
            dst = src;
        } else {
            dst = (src + 1) % Pages;
            pages[dst] = dest & ~PageMask;
            pageValid.set(dst);
            ++allocated;
        }
    }
    nextPage = (nextPage + allocated) % Pages;
    if (way >= Ways)
        way = replace();
    replace(way);
    auto &entry = entries[way];
    if (scan) {
        auto &pending = scans.back();
        pending.victim = way;
        pending.last = last;
        pending.displaced = std::move(entry);
    }
    entry.tag = last & PageMask & ~Addr(3);
    entry.slot = (last >> 1) & 1;
    entry.page = src;
    entry.targetPage = dst;
    entry.offset = dest & PageMask;
    entry.inst = inst;
    set(entry.target, target);
    active.set(way, !clearSn);
    if (clearSn) {
        DPRINTF(BTB, "Rocket clear sn=%llu last=%#x target=%#x way=%u "
                "plru=%#x mask=%#x\n", clearSn, last, dest, way, plru,
                active.to_ulong());
    } else {
        DPRINTF(BTB, "Rocket install last=%#x target=%#x way=%u plru=%#x "
                "mask=%#x\n", last, dest, way, plru, active.to_ulong());
    }
}

} // namespace gem5::branch_prediction
