/*
 * Copyright (c) 2011-2012, 2014 ARM Limited
 * Copyright (c) 2010,2022-2023 The University of Edinburgh
 * Copyright (c) 2012 Mark D. Hill and David A. Wood
 * All rights reserved
 *
 * The license below extends only to copyright in the software and shall
 * not be construed as granting a license to any other intellectual
 * property including but not limited to intellectual property relating
 * to a hardware implementation of the functionality of the software
 * licensed hereunder.  You may use the software subject to the license
 * terms below provided that you ensure that this notice is replicated
 * unmodified and in its entirety in all distributions of the software,
 * modified or unmodified, in source code or in binary form.
 *
 * Copyright (c) 2004-2005 The Regents of The University of Michigan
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

#include "cpu/pred/bpred_unit.hh"

#include <algorithm>

#include "arch/generic/pcstate.hh"
#include "base/compiler.hh"
#include "base/trace.hh"
#include "cpu/pred/rocket_btb.hh"
#include "cpu/pred/rocket_bht.hh"
#include "debug/Branch.hh"

namespace gem5
{

namespace branch_prediction
{

BPredUnit::BPredUnit(const Params &params)
    : SimObject(params),
      numThreads(params.numThreads),
      requiresBTBHit(params.requiresBTBHit),
      updateBTBAtSquash(params.updateBTBAtSquash),
      rocketPackets(params.rocketPackets),
      instShiftAmt(params.instShiftAmt),
      predHist(numThreads),
      btb(params.btb),
      ras(params.ras),
      cPred(params.conditionalBranchPred),
      overridingCPred(params.overridingBranchPred),
      iPred(params.indirectBranchPred),
      stats(this)
{
    if (rocketPackets) {
        auto *bht = dynamic_cast<RocketBHT *>(cPred);
        fatal_if(!bht || !dynamic_cast<RocketBTB *>(btb) ||
                 iPred || overridingCPred,
                 "Rocket packet mode requires RocketBHT/BTB without overrides");
        bht->usePacketTiming();
    }
}


probing::PMUUPtr
BPredUnit::pmuProbePoint(const char *name)
{
    probing::PMUUPtr ptr;
    ptr.reset(new probing::PMU(getProbeManager(), name));

    return ptr;
}

void
BPredUnit::regProbePoints()
{
    ppBranches = pmuProbePoint("Branches");
    ppMisses = pmuProbePoint("Misses");
}

void
BPredUnit::drainSanityCheck() const
{
    // We shouldn't have any outstanding requests when we resume from
    // a drained system.
    for ([[maybe_unused]] const auto& ph : predHist)
        assert(ph.empty());
}

Prediction
BPredUnit::predict(const StaticInstPtr &inst, const InstSeqNum &seqNum,
                   PCStateBase &pc, ThreadID tid)
{
    /** Perform the prediction. */
    PredictorHistory* bpu_history = nullptr;
    Prediction pred = predict(inst, seqNum, pc, tid, bpu_history);

    assert(bpu_history!=nullptr);

    /** Push the record into the history buffer */
    predHist[tid].push_front(bpu_history);

    DPRINTF(Branch, "[tid:%i] [sn:%llu] History entry added. "
            "predHist.size(): %i\n", tid, seqNum, predHist[tid].size());

    return pred;
}

void
BPredUnit::insertPredictorHistory(ThreadID tid, PredictorHistory *&bpu_history)
{
    predHist[tid].push_front(bpu_history);
}

bool
BPredUnit::packetHit(Addr packet) const
{
    const auto *rocket = dynamic_cast<const RocketBTB *>(btb);
    return rocket && rocket->packetHit(packet);
}

void
BPredUnit::endPacketCycle()
{
    if (auto *rocket = dynamic_cast<RocketBTB *>(btb))
        rocket->endPacketCycle();
}

bool
BPredUnit::packetTaken(ThreadID tid, Addr packet) const
{
    const auto *bht = dynamic_cast<const RocketBHT *>(cPred);
    return bht && bht->packetTaken(tid, packet);
}

void
BPredUnit::scanStack(ThreadID tid, PacketScan &scan, const PCStateBase &pc,
                     Addr start, Addr link, bool call)
{
    // BTB.scala:333-339. An accepted frontend operation is final, even
    // when a WB replay discards the packet before scalar decode.
    if (!ras)
        return;
    scan.rasPC = start;
    void *history = nullptr;
    if (call) {
        std::unique_ptr<PCStateBase> next(pc.clone());
        next->set(link);
        ras->push(tid, *next, history);
    } else if (auto *target = ras->pop(tid, history)) {
        scan.returnTarget = target->instAddr();
    }
    if (history)
        ras->commit(tid, false, call ? BranchType::CallIndirect :
                    BranchType::Return, history);
}

Prediction
BPredUnit::predict(const StaticInstPtr &inst, const InstSeqNum &seqNum,
                   PCStateBase &pc, ThreadID tid, PredictorHistory *&hist,
                   const PacketScan *scan)
{
    assert(hist == nullptr);

    Cycles totalLatency = Cycles(0);

    // See if branch predictor predicts taken.
    // If so, get its target addr either from the BTB or the RAS.
    // Save off branch stuff into `hist` so we can correct the predictor
    // if prediction was wrong.

    BranchType brType = getBranchType(inst);
    hist = new PredictorHistory(tid, seqNum, pc.instAddr(), inst);

    stats.lookups[tid][brType]++;
    ppBranches->notify(1);


    /* -----------------------------------------------
     * Get branch direction
     * -----------------------------------------------
     * Lookup the direction predictor for every
     * conditional branch. For unconditional branches
     * the direction is always taken
     */

    if (hist->uncond) {
        // Unconditional branches -----
        hist->condPred = true;
    } else {
        // Conditional branches -------
        ++stats.condPredicted;
        // RocketCore tags the packet containing the final halfword,
        // including a 32-bit branch split across two fetch packets.
        const Addr lookupPC = rocketPackets ?
            (pc.instAddr() + inst->size() - 2) & ~Addr(3) : pc.instAddr();
        Prediction condPred = cPred->lookup(tid, lookupPC, hist->bpHistory);
        hist->condPred = condPred.taken;

        if (overridingCPred) {

            Prediction secondaryPred = overridingCPred->lookup(
                tid, pc.instAddr(), hist->overridingBpHistory);
            if (secondaryPred.taken != hist->condPred) {
                // If the predictors disagree,
                // use the result of the overriding predictor
                // and incur its latency
                totalLatency += secondaryPred.latency;
                hist->condPred = secondaryPred.taken;
                hist->overridden = true;
            } else {
                // If the predictors agree,
                // use the result of the primary predictor
                totalLatency += condPred.latency;
            }
        } else {
            totalLatency += condPred.latency;
        }

        if (hist->condPred) {
            ++stats.condPredictedTaken;
        }
    }
    hist->predTaken = hist->condPred;

    DPRINTF(Branch,
            "[tid:%i, sn:%llu] Branch predictor predicted %i for PC:%#x %s\n",
            tid, seqNum, hist->condPred, hist->pc, toString(brType));


    // The direction is done now get the target address
    // from BTB, RAS or indirect predictor.
    hist->targetProvider = TargetProvider::NoTarget;

    /* -----------------------------------------------
     * Branch Target Buffer (BTB)
     * -----------------------------------------------
     * First check for a BTB hit. This will be done
     * regardless of whether the RAS or the indirect
     * predictor provide the final target. That is
     * necessary as modern front-end does not have a
     * chance to detect a branch without a BTB hit.
     */
    stats.BTBLookups++;
    auto *rocket = rocketPackets ? dynamic_cast<RocketBTB *>(btb) : nullptr;
    const Addr last = rocket ? hist->pc + inst->size() - 2 : hist->pc;
    if (rocket)
        rocket->begin(seqNum);
    // A not-taken lower slot and the following compressed jump share
    // one read. The upper instruction is not the middle of an RVI.
    const bool upper = rocket && scan && scan->upperTaken && (last & 2);
    BTBLookupResult btb_res = upper ? BTBLookupResult{} : rocket ?
        rocket->predict(last, brType, hist->condPred, hist->rocketWay,
                        inst->size() == 2, !scan) :
        btb->lookup(tid, pc.instAddr(), brType);
    if (upper)
        hist->rocketWay = RocketBTB::Ways;
    const PCStateBase *btb_target = btb_res.target;
    if (rocket) {
        DPRINTF(Branch, "Rocket response sn=%llu last=%#x way=%u target=%#x\n",
                seqNum, last, hist->rocketWay,
                btb_target ? btb_target->instAddr() : 0);
    }
    // The BTB and CBP are accessed in parallel. The total latency should be
    // the maximum of the bpred latency and the BTB latency.
    totalLatency = std::max(totalLatency, btb_res.latency);
    if (btb_target) {
        stats.BTBHits++;
        hist->btbHit = true;

        if (hist->predTaken) {
            hist->targetProvider = TargetProvider::BTB;
            set(hist->target, btb_target);
        }
    }

    DPRINTF(Branch, "[tid:%i, sn:%llu] PC:%#x BTB:%s\n",
            tid, seqNum, hist->pc,  (hist->btbHit) ? "hit" : "miss");


    // In a high performance CPU there is no other way than a BTB hit
    // to know about a branch instruction. In that case consolidate
    // indirect and RAS predictor only if there was a BTB it.
    // For low end CPUs predecoding might be used to identify branches.
    const bool branch_detected = (hist->btbHit || !requiresBTBHit);


    /* -----------------------------------------------
     * Return Address Stack (RAS)
     * -----------------------------------------------
     * Perform RAS operations for calls and returns.
     * Calls: push their RETURN address onto
     *    the RAS.
     * Return: pop the the return address from the
     *    top of the RAS.
     */
    if (rocket && scan && scan->rasPC == hist->pc) {
        if (scan->returnTarget != MaxAddr) {
            set(hist->target, pc);
            hist->target->set(scan->returnTarget);
            hist->targetProvider = TargetProvider::RAS;
        }
    } else if (rocket) {
        // S1 can steer a return but cannot mutate the stack. Only
        // Frontend.scala:268 (accepted S2, !wrong_path) writes it.
        if (!scan && ras && branch_detected && inst->isReturn()) {
            if (const auto *top = ras->peek(tid)) {
                set(hist->target, *top);
                hist->targetProvider = TargetProvider::RAS;
            }
        }
    } else if (ras && branch_detected) {
        if (inst->isCall()) {
            // In case of a call build the return address and
            // push it to the RAS.
            auto return_addr = inst->buildRetPC(pc, pc);
            ras->push(tid, *return_addr, hist->rasHistory);

            DPRINTF(Branch, "[tid:%i] [sn:%llu] Instr. %s was "
                    "a call, push return address %s onto the RAS\n",
                    tid, seqNum, pc, *return_addr);

        }
        else if (inst->isReturn()) {

            // If it's a return from a function call, then look up the
            // RETURN address in the RAS.
            const PCStateBase *return_addr = ras->pop(tid, hist->rasHistory);
            if (return_addr) {

                // Set the target to the return address
                set(hist->target, *return_addr);
                hist->targetProvider = TargetProvider::RAS;

                DPRINTF(Branch, "[tid:%i] [sn:%llu] Instr. %s is a "
                        "return, RAS poped return addr: %s\n",
                        tid, seqNum, pc, *hist->target);
            }
        }
    }


    /* -----------------------------------------------
     *  Indirect Predictor
     * -----------------------------------------------
     * For indirect branches/calls check the indirect
     * predictor if one is available. Not for returns.
     * Note that depending on the implementation a
     * indirect predictor might only return a target
     * for an indirect branch with a changing target.
     * As most indirect branches have a static target
     * using the target from the BTB is the optimal
     * to save space in the indirect predictor itself.
     */
    if (iPred && hist->predTaken && branch_detected &&
        inst->isIndirectCtrl() && !inst->isReturn()) {

        ++stats.indirectLookups;

        const PCStateBase *itarget =
            iPred->lookup(tid, seqNum, pc.instAddr(), hist->indirectHistory);

        if (itarget) {
            // Indirect predictor hit
            ++stats.indirectHits;
            hist->targetProvider = TargetProvider::Indirect;
            set(hist->target, *itarget);

            DPRINTF(Branch,
                    "[tid:%i, sn:%llu] Instruction %s predicted "
                    "indirect target is %s\n",
                    tid, seqNum, pc, *hist->target);
        } else {
            ++stats.indirectMisses;
            DPRINTF(Branch,
                    "[tid:%i, sn:%llu] PC:%#x no indirect target\n",
                    tid, seqNum, pc.instAddr());
        }
    }


    // On a cold packet the S2 scanner can supply a direct target or
    // the RAS head even when the S1 BTB had no target.
    if (rocket && !hist->btbHit && hist->condPred) {
        if (inst->isDirectCtrl()) {
            hist->target = inst->branchTarget(pc);
            hist->targetProvider = TargetProvider::BTB;
        }
        // Frontend.scala:312-319 gates only the S2 write. Steering
        // and the MEM port remain independent of the FQ mask.
        if ((!scan || (!scan->secondValid && !scan->wrongPath)) &&
            hist->target) {
            rocket->install(last, *hist->target, brType, inst,
                            hist->rocketWay, true);
        }
    }
    // Only a taken S2 scan marks the prediction entry as a replacement.
    // Without a low-tag match OHToUInt(idxHit) is zero, and MEM uses
    // that response slot for an unpredicted taken conditional.
    if (rocket && !hist->btbHit && !hist->condPred)
        hist->rocketWay = 0;
    // Frontend.scala:330-336 sets the replacement sentinel on the
    // entire response, including the lower branch's MEM prediction.
    if (rocket && scan && scan->upperTaken && !(last & 2) && !hist->condPred)
        hist->rocketWay = RocketBTB::Ways;

    /** ----------------------------------------------
     * Fallthrough
     * -----------------------------------------------
     * All the target predictors did their job.
     * If there is no target its either not taken or
     * a BTB miss. In that case we just fallthrough.
     * */
    if (hist->targetProvider == TargetProvider::NoTarget) {
        set(hist->target, pc);
        if (rocket && !hist->btbHit && hist->condPred &&
            inst->isIndirectCtrl()) {
            // Frontend.scala:123-146,263-269,326-337. A targetless
            // JALR still kills S1. Use that packet's predicted NPC.
            // A killed S1 read never advances history or pushes a link.
            const Addr s1 = (last & ~Addr(3)) + 4;
            const unsigned way = rocket->nextPacketWay(s1);
            const auto next = rocket->packetInst(way);
            bool taken = bool(next);
            if (next && next->isCondCtrl()) {
                void *snapshot = nullptr;
                taken = cPred->lookup(tid, s1, snapshot).taken;
                cPred->squash(tid, snapshot);
            }
            hist->target->set(rocket->unknownTarget(s1, way, taken));
            hist->predTaken = true;
            DPRINTF(Branch, "Rocket S2 unknown sn=%llu s1=%#x npc=%#x\n",
                    seqNum, s1, hist->target->instAddr());
        } else {
            inst->advancePC(*hist->target);
            hist->predTaken = false;
        }
    }
    // A predicted conditional edge to the sequential address does not
    // redirect the stream. Rocket recovers on wrong NPC, not direction.
    if (rocket && !hist->uncond &&
        hist->target->instAddr() == hist->pc + inst->size())
        hist->predTaken = false;
    stats.targetProvider[tid][hist->targetProvider]++;

    // The actual prediction is done.
    // For now the BPU assume its correct. The update
    // functions will correct the branch if needed.
    // If prediction and actual direction are the same
    // at commit the prediction was correct.
    hist->actuallyTaken = hist->predTaken;
    set(pc, *hist->target);

    DPRINTF(Branch, "%s(tid:%i, sn:%i, PC:%#x, %s) -> taken:%i, target:%s "
            "provider:%s\n", __func__, tid, seqNum, hist->pc,
            toString(brType), hist->predTaken, *hist->target,
            enums::TargetProviderStrings[hist->targetProvider]);


    /** ----------------------------------------------
     * Speculative history update
     * -----------------------------------------------
     * Now that the prediction is done the predictor
     * may update its histories speculative. (local
     * and global path). A later squash will revert
     * the history update if needed.
     * The actual prediction tables will updated once
     * we know the correct direction.
     **/
    cPred->updateHistories(tid, hist->pc, hist->uncond, hist->predTaken,
                           hist->target->instAddr(), hist->inst,
                           hist->bpHistory);
    // The next S1 packet samples history before this S2 advance. It
    // can be the sequential packet as well as a taken BTB target. Only
    // a taken S2 scan on a miss interposes a bubble between the reads.
    if (rocket && !hist->uncond && (hist->btbHit || !hist->condPred)) {
        if (auto *bht = dynamic_cast<RocketBHT *>(cPred))
            bht->forwardTarget(tid, hist->target->instAddr());
    }

    if (overridingCPred) {
        overridingCPred->updateHistories(
            tid, hist->pc, hist->uncond, hist->predTaken,
            hist->target->instAddr(), hist->inst, hist->overridingBpHistory);
    }

    if (iPred) {
        // Update the indirect predictor with the direction prediction
        iPred->update(tid, seqNum, hist->pc, false, hist->predTaken,
                      *hist->target, brType, hist->indirectHistory);
    }

    return Prediction{
        .taken = hist->predTaken,
        .latency = totalLatency,
    };
}


void
BPredUnit::restartRocket()
{
    discardAcceptedPackets(0);
    auto *rocket = dynamic_cast<RocketBTB *>(btb);
    auto *bht = dynamic_cast<RocketBHT *>(cPred);
    fatal_if(!rocketPackets || !rocket || !bht || !ras ||
             predHist.size() != 1 || !predHist[0].empty(),
             "Only an idle single-thread Rocket predictor can restart");
    rocket->restart();
    bht->restart();
    ras->reset();
}

void
BPredUnit::discardAcceptedPackets(ThreadID tid)
{
    auto *rocket = dynamic_cast<RocketBTB *>(btb);
    auto *bht = dynamic_cast<RocketBHT *>(cPred);
    if (!rocketPackets || !rocket || !bht || iPred || overridingCPred)
        return;

    // In-order WB has already retired all older branches. Frontend
    // enqueues are not undone, but none of these younger instructions
    // can generate RocketCore's mem_reg_valid && !take_pc_wb update.
    auto &queue = predHist[tid];
    while (!queue.empty()) {
        auto *hist = queue.back();
        DPRINTF(Branch, "[tid:%i, WB replay] Removing history for "
                "sn:%llu, PC:%#x\n", tid, hist->seqNum, hist->pc);
        rocket->finish(hist->seqNum);
        bht->discardAccepted(tid, hist->bpHistory);
        if (hist->rasHistory)
            ras->commit(tid, false, hist->type, hist->rasHistory);
        stats.squashes[tid][hist->type]++;
        delete hist;
        queue.pop_back();
    }
}

void
BPredUnit::killedPacket(ThreadID tid, InstSeqNum sn, Addr packet)
{
    if (!rocketPackets)
        return;
    auto *rocket = dynamic_cast<RocketBTB *>(btb);
    auto *bht = dynamic_cast<RocketBHT *>(cPred);
    if (rocket && bht)
        rocket->killedRead(sn, packet, bht->packetTaken(tid, packet));
}

void
BPredUnit::clearPacket(InstSeqNum sn, const PCStateBase &next, StaticInstPtr op)
{
    if (auto *rocket = dynamic_cast<RocketBTB *>(btb)) {
        const Addr last = next.instAddr() - 2;
        unsigned way = rocket->nextPacketWay(last);
        if (way == RocketBTB::Ways)
            way = 0;
        rocket->install(last, next, BranchType::NoBranch, op, way, false, sn);
    }
}

void
BPredUnit::recordDirection(ThreadID tid, InstSeqNum sn, bool taken)
{
    // Direction trains BHT even if there was no redirect. Do not recover
    // global history or train a target on a correct next PC.
    for (auto *hist : predHist[tid]) {
        if (hist->seqNum == sn) {
            hist->actuallyTaken = taken;
            return;
        }
    }
    panic("Missing Rocket branch history for sn:%llu", sn);
}

void
BPredUnit::update(const InstSeqNum &done_sn, ThreadID tid)
{
    DPRINTF(Branch, "[tid:%i] Committing branches until "
            "[sn:%llu]\n", tid, done_sn);

    while (!predHist[tid].empty() &&
            predHist[tid].back()->seqNum <= done_sn) {

        // Iterate from the back to front. Least recent
        // sequence number until the most recent done number
        commitBranch(tid, *predHist[tid].rbegin());

        delete predHist[tid].back();
        predHist[tid].pop_back();
        DPRINTF(Branch, "[tid:%i] [commit sn:%llu] pred_hist.size(): %i\n",
                tid, done_sn, predHist[tid].size());
    }
}

void
BPredUnit::commitBranch(ThreadID tid, PredictorHistory* &hist)
{
    if (rocketPackets) {
        if (auto *rocket = dynamic_cast<RocketBTB *>(btb))
            rocket->finish(hist->seqNum);
    }

    stats.committed[tid][hist->type]++;
    if (hist->mispredict) {
        stats.mispredicted[tid][hist->type]++;
        // stats for identifying miss-prediction due to BTB or predictor
        if (hist->actuallyTaken && !hist->btbHit) {
            stats.mispredictDueToBTBMiss[tid][hist->type]++;
        } else {
            stats.mispredictDueToPredictor[tid][hist->type]++;
        }
        ++stats.condIncorrect;
        ppMisses->notify(1);
    }


    DPRINTF(Branch, "Commit branch: sn:%llu, PC:%#x %s, "
                    "pred:%i, taken:%i, target:%#x\n",
                hist->seqNum, hist->pc, toString(hist->type),
                hist->predTaken, hist->actuallyTaken,
                hist->target->instAddr());

    // Update the branch predictor with the correct results.
    cPred->update(tid, hist->pc, hist->actuallyTaken, hist->bpHistory, false,
                  hist->inst, hist->target->instAddr());

    if (hist->inst->isCondCtrl()) {
        updateStatsOverriding(hist->condPred, hist->actuallyTaken,
                              hist->overridden);
    }

    // If the overriding predictor was used,
    // also update it with the correct result
    if (overridingCPred) {

        overridingCPred->update(tid, hist->pc, hist->actuallyTaken,
                                hist->overridingBpHistory, false, hist->inst,
                                hist->target->instAddr());
    }

    // Commit also Indirect predictor and RAS
    if (iPred) {
        iPred->commit(tid, hist->seqNum,
                           hist->indirectHistory);
    }

    if (ras) {
        ras->commit(tid, hist->mispredict,
                         hist->type,
                         hist->rasHistory);
    }

    // Correct BTB (at commit) -------------------------------------
    // Update the BTB for all committed taken branches.
    if (hist->actuallyTaken && !updateBTBAtSquash) { updateBTB(tid, hist); }
}



void
BPredUnit::squash(const InstSeqNum &squashed_sn, ThreadID tid)
{

    while (!predHist[tid].empty() &&
            predHist[tid].front()->seqNum > squashed_sn) {

        auto hist = predHist[tid].front();

        DPRINTF(Branch,
                "[tid:%i, squash sn:%llu] Removing history for "
                "sn:%llu, PC:%#x\n",
                tid, squashed_sn, hist->seqNum, hist->pc);

        squashHistory(tid, hist);

        predHist[tid].pop_front();

        DPRINTF(Branch, "[tid:%i] [squash sn:%llu] pred_hist.size(): %i\n",
                tid, squashed_sn, predHist[tid].size());
    }
}



void
BPredUnit::squashHistory(ThreadID tid, PredictorHistory* &history)
{
    if (rocketPackets) {
        auto *rocket = dynamic_cast<RocketBTB *>(btb);
        if (rocket)
            rocket->discard(history->seqNum);
    }

    stats.squashes[tid][history->type]++;
    DPRINTF(Branch, "[tid:%i] [squash sn:%llu] Incorrect: %s\n",
                tid, history->seqNum,
                toString(history->type));


    if (history->rasHistory) {
        assert(ras);

        DPRINTF(Branch, "[tid:%i] [squash sn:%llu] Incorrect call/return "
                "PC %#x. Fix RAS.\n", tid, history->seqNum,
                history->pc);

        ras->squash(tid, history->rasHistory);
    }

    if (iPred) {
        iPred->squash(tid, history->seqNum,
                        history->indirectHistory);
    }

    // This call will  delete the bpHistory.
    cPred->squash(tid, history->bpHistory);

    // If the overriding predictor was used, also squash it
    // This call will delete the overridingBpHistory.
    if (overridingCPred) {
        overridingCPred->squash(tid, history->overridingBpHistory);
        assert(history->overridingBpHistory == nullptr);
    }

    delete history;
    history = nullptr;
}


void
BPredUnit::squash(const InstSeqNum &squashed_sn,
                  const PCStateBase &corr_target,
                  bool actually_taken, ThreadID tid, bool from_commit)
{
    // Now that we know that a branch was mispredicted, we need to undo
    // all the branches that have been seen up until this branch and
    // fix up everything.
    // NOTE: This should be call conceivably in 2 scenarios:
    // (1) After an branch is executed, it updates its status in the ROB
    //     The commit stage then checks the ROB update and sends a signal to
    //     the fetch stage to squash history after the mispredict
    // (2) In the decode stage, you can find out early if a unconditional
    //     PC-relative, branch was predicted incorrectly. If so, a signal
    //     to the fetch stage is sent to squash history after the mispredict

    DPRINTF(Branch, "[tid:%i] Squash from %s start from sequence number %i, "
            "setting target to %s\n", tid, from_commit ? "commit" : "decode",
            squashed_sn, corr_target);

    // dump();

    // Squash All Branches AFTER this mispredicted branch
    // First the Prefetch history then the main history.
    if (rocketPackets) {
        if (auto *rocket = dynamic_cast<RocketBTB *>(btb))
            rocket->resolve(squashed_sn, corr_target, actually_taken);
    }
    squash(squashed_sn, tid);

    // If there's a squash due to a syscall, there may not be an entry
    // corresponding to the squash.  In that case, don't bother trying to
    // fix up the entry.
    if (!predHist[tid].empty()) {

        PredictorHistory *hist = predHist[tid].front();

        DPRINTF(Branch, "[tid:%i] [squash sn:%llu] Mispredicted: %s, PC:%#x\n",
                    tid, squashed_sn, toString(hist->type), hist->pc);

        // Update stats
        stats.corrected[tid][hist->type]++;
        if (hist->target &&
            (hist->target->instAddr() != corr_target.instAddr())) {
                stats.targetWrong[tid][hist->targetProvider]++;
        }

        // If the squash is comming from decode it can be
        // redirected earlier. Note that this branch might never get
        // committed as a preceeding branch was mispredicted
        if (!from_commit) {
            stats.earlyResteers[tid][hist->type]++;
        }


        // There are separate functions for in-order and out-of-order
        // branch prediction, but not for update. Therefore, this
        // call should take into account that the mispredicted branch may
        // be on the wrong path (i.e., OoO execution), and that the counter
        // counter table(s) should not be updated. Thus, this call should
        // restore the state of the underlying predictor, for instance the
        // local/global histories. The counter tables will be updated when
        // the branch actually commits.

        // Remember the correct direction and target for the update at commit.
        hist->mispredict = true;
        hist->actuallyTaken = actually_taken;
        set(hist->target,  corr_target);

        // Correct Direction predictor ------------------
        cPred->update(tid, hist->pc, actually_taken, hist->bpHistory, true,
                      hist->inst, corr_target.instAddr());

        // If the overriding predictor was used, also update it
        if (overridingCPred) {
            overridingCPred->update(tid, hist->pc, actually_taken,
                                    hist->overridingBpHistory, true,
                                    hist->inst, corr_target.instAddr());
        }

        // Correct Indirect predictor -------------------
        if (iPred) {
            iPred->update(tid, squashed_sn, hist->pc,
                            true, actually_taken, corr_target,
                            hist->type, hist->indirectHistory);
        }

        // Correct RAS ---------------------------------
        if (ras && !rocketPackets) {
            // The branch was taken and the RAS was not updated.
            // In case of call or return that needs to be fixed.
            if (actually_taken && (hist->rasHistory == nullptr)) {

                // A return has not poped the RAS.
                if (hist->type == BranchType::Return) {
                    DPRINTF(Branch, "[tid:%i] [squash sn:%llu] "
                        "Incorrectly predicted return [sn:%llu] PC: %#x\n",
                        tid, squashed_sn, hist->seqNum, hist->pc);

                    ras->pop(tid, hist->rasHistory);
                }

                // A call has not pushed a return address to the RAS.
                if (hist->call) {
                    // In case of a call build the return address and
                    // push it to the RAS.
                    auto return_addr = hist->inst->buildRetPC(
                                                    corr_target, corr_target);

                    if (hist->inst->size()) {
                        return_addr->set(hist->pc + hist->inst->size());
                    }

                    DPRINTF(Branch, "[tid:%i] [squash sn:%llu] "
                            "Incorrectly predicted call: [sn:%llu,PC:%#x] "
                            " Push return address %s onto RAS\n", tid,
                            squashed_sn, hist->seqNum, hist->pc,
                            *return_addr);
                    ras->push(tid, *return_addr, hist->rasHistory);
                }

            // The branch was not taken but the RAS modified.
            } else if (!actually_taken && (hist->rasHistory != nullptr)) {
                // The branch was not taken but the RAS was modified.
                // Needs to be fixed.
                ras->squash(tid, hist->rasHistory);
            }
        }

        // Correct BTB (at squash) -------------------------------------
        // Update the BTB for all mispredicted taken branches.
        if (actually_taken && updateBTBAtSquash) { updateBTB(tid, hist); }

    } else {
        DPRINTF(Branch,
                "[tid:%i] [sn:%llu] predHist empty, can't "
                "update\n",
                tid, squashed_sn);
    }
}

void
BPredUnit::updateBTB(ThreadID tid, PredictorHistory *&hist)
{
    // If a BTB hit is not required to identify branches
    // (requiresBTBHit=False) we will not install `returns`
    // and `indirect` branchee into the BTB.
    if (!requiresBTBHit) {
        if (hist->inst->isReturn() && !rocketPackets) return;
        // For indirect branches we do install them if there is no
        // indirector available
        if (iPred && hist->inst->isIndirectCtrl()) return;
    }

    DPRINTF(Branch, "[tid:%i] BTB Update for [sn:%llu] PC %#x -> T:%#x\n", tid,
            hist->seqNum, hist->pc, hist->target->instAddr());

    if (!hist->btbHit) {
        ++stats.BTBMispredicted;
        if (hist->condPred) ++stats.predTakenBTBMiss;
    }

    stats.uniqueBranches.insert(hist->pc);
    stats.BTBUpdates++;
    auto *rocket = rocketPackets ? dynamic_cast<RocketBTB *>(btb) : nullptr;
    if (rocket) {
        rocket->install(hist->pc + hist->inst->size() - 2, *hist->target,
                        hist->type, hist->inst, hist->rocketWay);
    } else {
        btb->update(tid, hist->pc, *hist->target, hist->type, hist->inst);
    }
    btb->incorrectTarget(hist->pc, hist->type);
}

void
BPredUnit::branchPlaceholder(ThreadID tid, Addr pc, bool uncond,
                             PredictorHistory *&hist)
{
    // Delegate to conditional predictor
    cPred->branchPlaceholder(tid, pc, uncond, hist->bpHistory);
    // If the overriding predictor is used, also call it
    if (overridingCPred) {
        overridingCPred->branchPlaceholder(tid, pc, uncond,
                                           hist->overridingBpHistory);
    }
}

void
BPredUnit::dump()
{
    int i = 0;
    for (const auto& ph : predHist) {
        if (!ph.empty()) {
            auto hist = ph.begin();

            cprintf("predHist[%i].size(): %i\n", i++, ph.size());

            while (hist != ph.end()) {
                cprintf("sn:%llu], PC:%#x, tid:%i, predTaken:%i, "
                        "bpHistory:%#x, rasHistory:%#x\n",
                        (*hist)->seqNum, (*hist)->pc,
                        (*hist)->tid, (*hist)->predTaken,
                        (*hist)->bpHistory, (*hist)->rasHistory);
                hist++;
            }

            cprintf("\n");
        }
    }
}

void
BPredUnit::updateStatsOverriding(bool prediction, bool actuallyTaken,
                                 bool overridden)
{
    if (prediction != actuallyTaken) {
        if (overridden) {
            ++stats.condWrongOverridden;
        } else {
            ++stats.condWrongBasePred;
        }
    } else {
        if (overridden) {
            ++stats.condCorrectOverridden;
        } else {
            ++stats.condCorrectBasePred;
        }
    }
}

BPredUnit::BPredUnitStats::BPredUnitStats(BPredUnit *bp)
    : statistics::Group(bp),
      uniqueBranches(),
      ADD_STAT(lookups, statistics::units::Count::get(),
               "Number of BP lookups"),
      ADD_STAT(squashes, statistics::units::Count::get(),
               "Number of branches that got squashed (completely removed) as "
               "an earlier branch was mispredicted."),
      ADD_STAT(corrected, statistics::units::Count::get(),
               "Number of branches that got corrected but not yet commited. "
               "Branches get corrected by decode or after execute. Also a "
               "branch misprediction can be detected out-of-order. Therefore, "
               "a corrected branch might not end up beeing committed in case "
               "an even earlier branch was mispredicted"),
      ADD_STAT(earlyResteers, statistics::units::Count::get(),
               "Number of branches that got redirected after decode."),
      ADD_STAT(committed, statistics::units::Count::get(),
               "Number of branches finally committed "),
      ADD_STAT(mispredicted, statistics::units::Count::get(),
               "Number of committed branches that were mispredicted."),
      ADD_STAT(mispredictDueToPredictor, statistics::units::Count::get(),
               "Number of committed branches that were mispredicted by the "
               "predictor."),
      ADD_STAT(
          mispredictDueToBTBMiss, statistics::units::Count::get(),
          "Number of committed branches that were mispredicted because of "
          "a BTB miss."),
      ADD_STAT(targetProvider, statistics::units::Count::get(),
               "The component providing the target for taken branches"),
      ADD_STAT(targetWrong, statistics::units::Count::get(),
               "Number of branches where the target was incorrect or not "
               "available at prediction time."),
      ADD_STAT(condPredicted, statistics::units::Count::get(),
               "Number of conditional branches predicted"),
      ADD_STAT(condPredictedTaken, statistics::units::Count::get(),
               "Number of conditional branches predicted as taken"),
      ADD_STAT(condIncorrect, statistics::units::Count::get(),
               "Number of conditional branches incorrect"),
      ADD_STAT(predTakenBTBMiss, statistics::units::Count::get(),
               "Number of branches predicted taken but missed in BTB"),
      ADD_STAT(condWrongBasePred, statistics::units::Count::get(),
               "Number of branches predicted wrong with the "
               "base predictor (not overridden)"),
      ADD_STAT(condWrongOverridden, statistics::units::Count::get(),
               "Number of branches predicted wrong after being overridden"),
      ADD_STAT(condCorrectBasePred, statistics::units::Count::get(),
               "Number of branches predicted correctly only by the "
               "base predictor (not overridden)"),
      ADD_STAT(condCorrectOverridden, statistics::units::Count::get(),
               "Number of branches predicted correctly "
               "after being overridden"),
      ADD_STAT(BTBUniqueBranches, statistics::units::Count::get(),
               "Number of unique branches encountered by the BTB"),
      ADD_STAT(BTBLookups, statistics::units::Count::get(),
               "Number of BTB lookups"),
      ADD_STAT(BTBUpdates, statistics::units::Count::get(),
               "Number of BTB updates"),
      ADD_STAT(BTBHits, statistics::units::Count::get(), "Number of BTB hits"),
      ADD_STAT(BTBHitRatio, statistics::units::Ratio::get(), "BTB Hit Ratio",
               BTBHits / BTBLookups),
      ADD_STAT(BTBMispredicted, statistics::units::Count::get(),
               "Number BTB mispredictions. No target found or target wrong"),
      ADD_STAT(indirectLookups, statistics::units::Count::get(),
               "Number of indirect predictor lookups."),
      ADD_STAT(indirectHits, statistics::units::Count::get(),
               "Number of indirect target hits."),
      ADD_STAT(indirectMisses, statistics::units::Count::get(),
               "Number of indirect misses."),
      ADD_STAT(indirectMispredicted, statistics::units::Count::get(),
               "Number of mispredicted indirect branches.")

{
    using namespace statistics;
    BTBHitRatio.precision(6);

    lookups
        .init(bp->numThreads, enums::Num_BranchType)
        .flags(total | pdf);
    lookups.ysubnames(enums::BranchTypeStrings);

    squashes
        .init(bp->numThreads, enums::Num_BranchType)
        .flags(total | pdf);
    squashes.ysubnames(enums::BranchTypeStrings);

    corrected
        .init(bp->numThreads, enums::Num_BranchType)
        .flags(total | pdf);
    corrected.ysubnames(enums::BranchTypeStrings);

    earlyResteers
        .init(bp->numThreads, enums::Num_BranchType)
        .flags(total | pdf);
    earlyResteers.ysubnames(enums::BranchTypeStrings);

    committed
        .init(bp->numThreads, enums::Num_BranchType)
        .flags(total | pdf);
    committed.ysubnames(enums::BranchTypeStrings);

    mispredicted
        .init(bp->numThreads, enums::Num_BranchType)
        .flags(total | pdf);
    mispredicted.ysubnames(enums::BranchTypeStrings);

    mispredictDueToPredictor
        .init(bp->numThreads, enums::Num_BranchType)
        .flags(total | pdf);
    mispredictDueToPredictor.ysubnames(enums::BranchTypeStrings);

    mispredictDueToBTBMiss
        .init(bp->numThreads, enums::Num_BranchType)
        .flags(total | pdf);
    mispredictDueToBTBMiss.ysubnames(enums::BranchTypeStrings);

    targetProvider
        .init(bp->numThreads, enums::Num_TargetProvider)
        .flags(total | pdf);
    targetProvider.ysubnames(enums::TargetProviderStrings);

    targetWrong
        .init(bp->numThreads, enums::Num_BranchType)
        .flags(total | pdf);
    targetWrong.ysubnames(enums::BranchTypeStrings);

}

void
BPredUnit::BPredUnitStats::preDumpStats()
{
    BTBUniqueBranches = uniqueBranches.size();
}

void
BPredUnit::BPredUnitStats::resetStats()
{
    statistics::Group::resetStats();

    uniqueBranches.clear();
}

} // namespace branch_prediction
} // namespace gem5
