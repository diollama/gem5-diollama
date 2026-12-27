/*
 * Copyright (c) 2013-2014,2016 ARM Limited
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

#include "cpu/minor/fetch2.hh"

#include <cstring>
#include <string>

#include "arch/generic/decoder.hh"
#include "base/logging.hh"
#include "base/trace.hh"
#include "cpu/minor/pipeline.hh"
#include "cpu/null_static_inst.hh"
#include "cpu/pred/bpred_unit.hh"
#include "debug/Branch.hh"
#include "debug/Fetch.hh"
#include "debug/MinorTrace.hh"

namespace gem5
{

namespace minor
{

Fetch2::Fetch2(const std::string &name,
    MinorCPU &cpu_,
    const BaseMinorCPUParams &params,
    Latch<ForwardLineData>::Output inp_,
    Latch<BranchData>::Output branchInp_,
    Latch<BranchData>::Input predictionOut_,
    Latch<ForwardInstData>::Input out_,
    std::vector<InputBuffer<ForwardInstData>> &next_stage_input_buffer) :
    Named(name),
    cpu(cpu_),
    inp(inp_),
    branchInp(branchInp_),
    predictionOut(predictionOut_),
    out(out_),
    nextStageReserve(next_stage_input_buffer),
    outputWidth(params.decodeInputWidth),
    processMoreThanOneInput(params.fetch2CycleInput),
    branchPredictor(*params.branchPred),
    fetchInfo(params.numThreads),
    threadPriority(0), stats(&cpu_)
{
    if (outputWidth < 1)
        fatal("%s: decodeInputWidth must be >= 1 (%d)\n", name, outputWidth);

    if (params.fetch2InputBufferSize < 1) {
        fatal("%s: fetch2InputBufferSize must be >= 1 (%d)\n", name,
        params.fetch2InputBufferSize);
    }

    /* Per-thread input buffers */
    for (ThreadID tid = 0; tid < params.numThreads; tid++) {
        inputBuffer.push_back(
            InputBuffer<ForwardLineData>(
                name + ".inputBuffer" + std::to_string(tid), "lines",
                params.fetch2InputBufferSize));
    }
}

const ForwardLineData *
Fetch2::getInput(ThreadID tid)
{
    /* Get a line from the inputBuffer to work with */
    if (!inputBuffer[tid].empty()) {
        return &(inputBuffer[tid].front());
    } else {
        return NULL;
    }
}

void
Fetch2::popInput(ThreadID tid)
{
    if (!inputBuffer[tid].empty()) {
        if (branchPredictor.usesRocketPackets())
            fetchInfo[tid].scans.pop_front();
        inputBuffer[tid].front().freeLine();
        inputBuffer[tid].pop();
    }

    fetchInfo[tid].inputIndex = 0;
}

void
Fetch2::dumpAllInput(ThreadID tid)
{
    DPRINTF(Fetch, "Dumping whole input buffer\n");
    while (!inputBuffer[tid].empty())
        popInput(tid);

    fetchInfo[tid].inputIndex = 0;
}

void
Fetch2::updateBranchPrediction(const BranchData &branch)
{
    MinorDynInstPtr inst = branch.inst;

    /* Don't even consider instructions we didn't try to predict or faults */
    if (inst->isFault() || !inst->triedToPredict)
        return;

    switch (branch.reason) {
      case BranchData::NoBranch:
        /* No data to update */
        break;
      case BranchData::Interrupt:
        /* Never try to predict interrupts */
        break;
      case BranchData::SuspendThread:
        /* Don't need to act on suspends */
        break;
      case BranchData::HaltFetch:
        /* Don't need to act on fetch wakeup */
        break;
      case BranchData::BranchPrediction:
        /* Shouldn't happen.  Fetch2 is the only source of
         *  BranchPredictions */
        break;
      case BranchData::UnpredictedBranch:
        /* Unpredicted branch or barrier */
        DPRINTF(Branch, "Unpredicted branch seen inst: %s\n", *inst);
        branchPredictor.squash(inst->id.fetchSeqNum,
            *branch.target, true, inst->id.threadId);
        // Update after squashing to accomodate O3CPU
        // using the branch prediction code.
        branchPredictor.update(inst->id.fetchSeqNum,
            inst->id.threadId);
        break;
      case BranchData::CorrectlyPredictedBranch:
        /* Predicted taken, was taken */
        DPRINTF(Branch, "Branch predicted correctly inst: %s\n", *inst);
        branchPredictor.update(inst->id.fetchSeqNum,
            inst->id.threadId);
        break;
      case BranchData::BadlyPredictedBranch:
        /* Predicted taken, not taken */
        DPRINTF(Branch, "Branch mis-predicted inst: %s\n", *inst);
        branchPredictor.squash(inst->id.fetchSeqNum,
            *branch.target /* Not used */, false, inst->id.threadId);
        // Update after squashing to accomodate O3CPU
        // using the branch prediction code.
        branchPredictor.update(inst->id.fetchSeqNum,
            inst->id.threadId);
        break;
      case BranchData::BadlyPredictedBranchTarget:
        /* Predicted taken, was taken but to a different target */
        DPRINTF(Branch, "Branch mis-predicted target inst: %s target: %s\n",
            *inst, *branch.target);
        branchPredictor.squash(inst->id.fetchSeqNum,
            *branch.target, true, inst->id.threadId);
        if (branchPredictor.usesRocketPackets())
            branchPredictor.update(inst->id.fetchSeqNum, inst->id.threadId);
        break;
    }
}

// Rocket's MEM CFI set contains branches, JAL and JALR only.  A
// serializing xRET changes privilege and redirects at WB, not via RAS.
static bool
privilegedReturn(const StaticInstPtr &inst)
{
    return inst->isReturn() && inst->isSerializeAfter();
}

const PCStateBase *
Fetch2::predictPacket(const ForwardLineData &line)
{
    const auto tid = line.id.threadId;
    auto &info = fetchInfo[tid];
    if (!branchPredictor.usesRocketPackets() || line.lineWidth != 4 ||
        line.fetchAddr != line.lineBaseAddr || info.response)
        return nullptr;

    // IBuf.scala: a residual high halfword can be consumed while the
    // next packet already steers S1. Reserve its sequence number, but
    // never look past a partial RVI or an earlier control instruction.
    auto sequence = info.fetchSeqNum;
    if (const auto *prior = getInput(tid)) {
        if (!info.havePC || prior->isFault() || prior->lineWidth != 4 ||
            prior->id.streamSeqNum != line.id.streamSeqNum ||
            prior->id.predictionSeqNum != line.id.predictionSeqNum ||
            prior->id.lineSeqNum + 1 != line.id.lineSeqNum ||
            prior->lineBaseAddr + 4 != line.fetchAddr ||
            info.pc->instAddr() + 2 != line.fetchAddr)
            return nullptr;
        uint16_t half;
        std::memcpy(&half, prior->line + 2, sizeof(half));
        const unsigned quadrant = half & 3;
        const unsigned funct3 = half >> 13;
        if (quadrant == 3 || (quadrant == 1 && funct3 >= 5) ||
            (quadrant == 2 && funct3 == 4 && !(half & 0x7c)))
            return nullptr;
        ++sequence;
    } else if (info.havePC && info.pc->instAddr() != line.fetchAddr) {
        return nullptr;
    }

    // S1 can steer the next request before this packet reaches Fetch2.
    // Only use an intact BTB instruction: a straddling or partial word
    // must be assembled by the decoder before it can be scanned.
    uint32_t word;
    std::memcpy(&word, line.line, sizeof(word));
    if ((word & 3) != 3)
        return nullptr;
    auto inst = branchPredictor.BTBGetInst(tid, line.fetchAddr + 2);
    if (!inst || inst->size() != 4 || uint32_t(inst->getEMI()) != word ||
        !inst->isControl() || privilegedReturn(inst))
        return nullptr;
    auto &response = info.response;
    response = new MinorDynInst(inst, line.id);
    response->id.fetchSeqNum = sequence;
    set(response->pc, info.havePC ? *info.pc : *line.pc);
    response->pc->set(line.fetchAddr);
    auto next = std::unique_ptr<PCStateBase>(response->pc->clone());
    response->predictedTaken =
        branchPredictor.predict(inst, sequence, *next, tid).taken;
    if (response->predictedTaken)
        response->predictedTarget = std::move(next);
    DPRINTF(Fetch, "Rocket S1 sn=%llu pc=%#x taken=%d\n",
            sequence, line.fetchAddr, response->predictedTaken);
    return response->predictedTarget.get();
}

void
Fetch2::predictBranch(MinorDynInstPtr inst, BranchData &branch)
{
    Fetch2ThreadInfo &thread = fetchInfo[inst->id.threadId];

    assert(!inst->predictedTaken);
    if (branchPredictor.usesRocketPackets() &&
        privilegedReturn(inst->staticInst))
        return;

    bool scan = false;

    /* Skip non-control/sys call instructions */
    if (inst->staticInst->isControl() || inst->staticInst->isSyscall()){
        std::unique_ptr<PCStateBase> inst_pc(inst->pc->clone());

        /* Tried to predict */
        inst->triedToPredict = true;

        DPRINTF(Branch, "Trying to predict for inst: %s\n", *inst);

        cpu.fetchStats[inst->id.threadId]->numBranches++;
        if (branchPredictor.usesRocketPackets()) {
            branch_prediction::BPredUnit::PredictorHistory *history = nullptr;
            inst->predictedTaken = branchPredictor.predict(inst->staticInst,
                inst->id.fetchSeqNum, *inst_pc, inst->id.threadId, history,
                &thread.scans.front()).taken;
            branchPredictor.insertPredictorHistory(inst->id.threadId, history);
            // The S2 scanner kills S1 even when the decoded direct target
            // equals the sequential PC. This is not a MEM misprediction.
            scan = !history->btbHit && history->condPred &&
                   inst->staticInst->isDirectCtrl();
        } else {
            inst->predictedTaken = branchPredictor.predict(inst->staticInst,
                inst->id.fetchSeqNum, *inst_pc, inst->id.threadId).taken;
        }
        if (inst->predictedTaken || scan) {
            set(branch.target, *inst_pc);
            set(inst->predictedTarget, inst_pc);
        }
    } else {
        DPRINTF(Branch, "Not attempting prediction for inst: %s\n", *inst);
    }

    /* If we predict taken, set branch and update sequence numbers */
    if (inst->predictedTaken || scan) {
        /* Update the predictionSeqNum and remember the streamSeqNum that it
         *  was associated with */
        thread.expectedStreamSeqNum = inst->id.streamSeqNum;

        BranchData new_branch = BranchData(BranchData::BranchPrediction,
            inst->id.threadId,
            inst->id.streamSeqNum, thread.predictionSeqNum + 1,
            *inst->predictedTarget, inst);

        /* Mark with a new prediction number by the stream number of the
         *  instruction causing the prediction */
        thread.predictionSeqNum++;
        branch = new_branch;

        DPRINTF(Branch, "Branch predicted taken inst: %s target: %s"
            " new predictionSeqNum: %d\n",
            *inst, *inst->predictedTarget, thread.predictionSeqNum);
    }
}

const PCStateBase *
Fetch2::partialReplayPC(ThreadID tid, Addr packet)
{
    // IBuf.scala:82,92. A replay on the high half of an instruction
    // restarts at the buffered low half, not the failing packet address.
    auto &info = fetchInfo[tid];
    if (!info.havePC || !inputBuffer[tid].empty() ||
        (packet & 3) || info.pc->instAddr() + 2 != packet)
        return nullptr;

    // Re-enter through the normal redirected-upper-half decoder reset.
    info.havePC = false;
    return info.pc.get();
}

void
Fetch2::invalidatePacket(const MinorDynInstPtr &inst)
{
    if (!inputBuffer[inst->id.threadId].empty())
        return;
    auto next = std::unique_ptr<PCStateBase>(inst->pc->clone());
    inst->staticInst->advancePC(*next);
    branchPredictor.clearPacket(inst->id.fetchSeqNum, *next, inst->staticInst);
}

void
Fetch2::restartHistory()
{
    auto &thread = fetchInfo[0];
    thread.inputIndex = 0;
    thread.havePC = false;
    thread.scans.clear();
    thread.nextHalf = MaxAddr;
    thread.lowHalf = 0;
    thread.wrongPath = false;
    branchPredictor.restartRocket();
}

void
Fetch2::resolveBranch(const BranchData &branch_inp)
{
    /* React to branches from Execute to update local branch prediction
     *  structures */
    updateBranchPrediction(branch_inp);

    /* If a branch arrives, don't try and do anything about it.  Only
     *  react to your own predictions */
    if (branch_inp.isStreamChange()) {
        auto &pending = fetchInfo[branch_inp.threadId].response;
        if (pending) {
            if (!pending->triedToPredict)
                branchPredictor.squash(pending->id.fetchSeqNum - 1,
                                       branch_inp.threadId);
            pending = nullptr;
        }
        // A memory retry carries a bubble, not a predicted branch.
        // Drop the unconsumed S1 above first; older accepted scans keep
        // their frontend effects but must never train on a later commit.
        if (branchPredictor.usesRocketPackets() &&
            (!branch_inp.isBranch() ||
             (branch_inp.reason == BranchData::UnpredictedBranch &&
              !branch_inp.inst->triedToPredict)))
            branchPredictor.discardAcceptedPackets(branch_inp.threadId);
        DPRINTF(Fetch, "Dumping all input as a stream changing branch"
            " has arrived\n");
        dumpAllInput(branch_inp.threadId);
        fetchInfo[branch_inp.threadId].wrongPath = false;
        fetchInfo[branch_inp.threadId].nextHalf = MaxAddr;
        fetchInfo[branch_inp.threadId].havePC = false;
    }
}

void
Fetch2::acceptPacket(const ForwardLineData &line)
{
    const auto tid = line.id.threadId;
    auto &info = fetchInfo[tid];
    auto &slots = info.scans;
    DPRINTF(Fetch, "Rocket FQ pc=%#x occupied=%u\n", line.fetchAddr,
            unsigned(slots.size()));
    const bool second = slots.size() >= 2;
    auto &scan = slots.emplace_back();
    scan.secondValid = second;
    scan.wrongPath = info.wrongPath;
    const bool partial = info.nextHalf == line.fetchAddr;
    info.nextHalf = MaxAddr;
    if (line.isFault() || line.lineWidth != 4 || info.wrongPath)
        return;

    // Frontend.scanInsns: scan the two halfwords in order. A 32-bit
    // instruction belongs to the packet carrying its last halfword.
    // Even an S1 hit must pass this gate. The scalar decoder may still
    // own a preceding halfword; feeding it here would corrupt its state.
    uint16_t halves[2];
    std::memcpy(halves, line.line, sizeof(halves));
    bool pending = partial;
    bool lowerBranch = false;
    for (unsigned i = (line.fetchAddr >> 1) & 1; i < 2; ++i) {
        const Addr pc = line.lineBaseAddr + 2 * i;
        const unsigned bits = halves[i];
        bool call, ret, indirect;
        const Addr start = pending ? pc - 2 : pc;
        if (pending) {
            pending = false;
            const unsigned word = (bits << 16) | info.lowHalf;
            if (i == 0 && (word & 127) == 0x63) {
                if (branchPredictor.packetTaken(tid, line.lineBaseAddr))
                    return;
                lowerBranch = true;
            }
            indirect = (word & 127) == 0x67;
            if (!indirect && (word & 127) != 0x6f)
                continue;
            call = word & 0x80;
            ret = indirect && !call && ((word >> 15) & 27) == 1;
        } else if ((bits & 3) == 3) {
            info.lowHalf = bits;
            pending = true;
            continue;
        } else {
            if (i == 0 && (bits & 0xc003) == 0xc001) {
                if (branchPredictor.packetTaken(tid, line.lineBaseAddr))
                    return;
                lowerBranch = true;
            }
            if ((bits & 0xe003) == 0xa001) {
                scan.upperTaken = lowerBranch;
                return;
            }
            if ((bits & 0xe07f) != 0x8002 || !(bits & 0xf80))
                continue;
            indirect = true;
            call = bits & 0x1000;
            ret = !call && ((bits >> 7) & 27) == 1;
        }

        scan.upperTaken = lowerBranch;
        if (call || ret)
            branchPredictor.scanStack(tid, scan, *line.pc, start, pc + 2, call);
        if (indirect && scan.returnTarget == MaxAddr &&
            (lowerBranch || !branchPredictor.packetHit(pc)))
            info.wrongPath = true;
        return;
    }
    if (pending)
        info.nextHalf = line.lineBaseAddr + 4;
}

void
Fetch2::evaluate(bool scalar_id_busy, bool memory_stall)
{
    if (!inp.outputWire->isBubble()) {
        const auto tid = inp.outputWire->id.threadId;
        if (branchPredictor.usesRocketPackets())
            acceptPacket(*inp.outputWire);
        inputBuffer[tid].setTail(*inp.outputWire);
    }

    ForwardInstData &insts_out = *out.inputWire;
    BranchData prediction;
    resolveBranch(*branchInp.outputWire);

    assert(insts_out.isBubble());
    /* Even when blocked, clear out input lines with the wrong
     *  prediction sequence number */
    for (ThreadID tid = 0; tid < cpu.numThreads; tid++) {
        Fetch2ThreadInfo &thread = fetchInfo[tid];

        thread.blocked = memory_stall || !nextStageReserve[tid].canReserve();

        const ForwardLineData *line_in = getInput(tid);

        while (line_in &&
            thread.expectedStreamSeqNum == line_in->id.streamSeqNum &&
            thread.predictionSeqNum != line_in->id.predictionSeqNum)
        {
            DPRINTF(Fetch, "Discarding line %s"
                " due to predictionSeqNum mismatch (expected: %d)\n",
                line_in->id, thread.predictionSeqNum);

            popInput(tid);
            fetchInfo[tid].havePC = false;

            if (processMoreThanOneInput) {
                DPRINTF(Fetch, "Wrapping\n");
                line_in = getInput(tid);
            } else {
                line_in = NULL;
            }
        }
    }

    ThreadID tid = getScheduledThread();
    DPRINTF(Fetch, "Scheduled Thread: %d\n", tid);

    assert(insts_out.isBubble());
    if (tid != InvalidThreadID) {
        Fetch2ThreadInfo &fetch_info = fetchInfo[tid];

        const ForwardLineData *line_in = getInput(tid);

        unsigned int output_index = 0;

        /* Pack instructions into the output while we can.  This may involve
         * using more than one input line.  Note that lineWidth will be 0
         * for faulting lines */
        while (line_in &&
            (line_in->isFault() ||
                fetch_info.inputIndex < line_in->lineWidth) && /* More input */
            output_index < outputWidth && /* More output to fill */
            prediction.isBubble() /* No predicted branch */)
        {
            ThreadContext *thread = cpu.getContext(line_in->id.threadId);
            InstDecoder *decoder = thread->getDecoderPtr();

            /* Discard line due to prediction sequence number being wrong but
             * without the streamSeqNum number having changed */
            bool discard_line =
                fetch_info.expectedStreamSeqNum == line_in->id.streamSeqNum &&
                fetch_info.predictionSeqNum != line_in->id.predictionSeqNum;

            /* Set the PC if the stream changes.  Setting havePC to false in
             *  a previous cycle handles all other change of flow of control
             *  issues */
            bool set_pc =
                fetch_info.lastStreamSeqNum != line_in->id.streamSeqNum;

            // IBuf.scala: a redirected upper halfword has no buffered
            // predecessor. If it starts a 32-bit instruction, only its
            // low half can enter IBuf in this cycle, even with another
            // FQ packet queued. Sequential straddles already have a tail.
            const bool upperEntry = branchPredictor.usesRocketPackets() &&
                (!fetch_info.havePC || set_pc) && !line_in->isFault() &&
                line_in->lineWidth == 4 &&
                line_in->fetchAddr == line_in->lineBaseAddr + 2;

            // IBuf.scala:39-61,85-104. A predicted target cannot use
            // the same FQ dequeue as its still queued predecessor. Leave
            // its first half in the FQ; S2 has already scanned it above.
            if (upperEntry && scalar_id_busy && !set_pc && !discard_line)
                break;

            if (!discard_line && (!fetch_info.havePC || set_pc)) {
                /* Set the inputIndex to be the MachInst-aligned offset
                 *  from lineBaseAddr of the new PC value */
                fetch_info.inputIndex =
                    (line_in->pc->instAddr() & decoder->pcMask()) -
                    line_in->lineBaseAddr;
                DPRINTF(Fetch, "Setting new PC value: %s inputIndex: 0x%x"
                    " lineBaseAddr: 0x%x lineWidth: 0x%x\n",
                    *line_in->pc, fetch_info.inputIndex, line_in->lineBaseAddr,
                    line_in->lineWidth);
                set(fetch_info.pc, line_in->pc);
                fetch_info.havePC = true;
                decoder->reset();
            }

            /* The generated instruction.  Leave as NULL if no instruction
             *  is to be packed into the output */
            MinorDynInstPtr dyn_inst = NULL;

            if (discard_line) {
                /* Rest of line was from an older prediction in the same
                 *  stream */
                DPRINTF(Fetch, "Discarding line %s (from inputIndex: %d)"
                    " due to predictionSeqNum mismatch (expected: %d)\n",
                    line_in->id, fetch_info.inputIndex,
                    fetch_info.predictionSeqNum);
            } else if (line_in->isFault()) {
                /* Pack a fault as a MinorDynInst with ->fault set */

                /* Make a new instruction and pick up the line, stream,
                 *  prediction, thread ids from the incoming line */
                dyn_inst = new MinorDynInst(nullStaticInstPtr, line_in->id);

                /* Fetch and prediction sequence numbers originate here */
                dyn_inst->id.fetchSeqNum = fetch_info.fetchSeqNum;
                dyn_inst->id.predictionSeqNum = fetch_info.predictionSeqNum;
                /* To complete the set, test that exec sequence number has
                 *  not been set */
                assert(dyn_inst->id.execSeqNum == 0);

                set(dyn_inst->pc, fetch_info.pc);

                /* Pack a faulting instruction but allow other
                 *  instructions to be generated. (Fetch2 makes no
                 *  immediate judgement about streamSeqNum) */
                dyn_inst->fault = line_in->fault;
                DPRINTF(Fetch, "Fault being passed output_index: "
                    "%d: %s\n", output_index, dyn_inst->fault->name());
            } else {
                uint8_t *line = line_in->line;

                /* The instruction is wholly in the line, can just copy. */
                memcpy(decoder->moreBytesPtr(), line + fetch_info.inputIndex,
                        decoder->moreBytesSize());

                if (!decoder->instReady()) {
                    decoder->moreBytes(*fetch_info.pc,
                        line_in->lineBaseAddr + fetch_info.inputIndex);
                    DPRINTF(Fetch, "Offering MachInst to decoder addr: 0x%x\n",
                            line_in->lineBaseAddr + fetch_info.inputIndex);
                }

                /* Maybe make the above a loop to accomodate ISAs with
                 *  instructions longer than sizeof(MachInst) */

                if (decoder->instReady()) {
                    /* Note that the decoder can update the given PC.
                     *  Remember not to assign it until *after* calling
                     *  decode */
                    StaticInstPtr decoded_inst =
                        decoder->decode(*fetch_info.pc);

                    /* Make a new instruction and pick up the line, stream,
                     *  prediction, thread ids from the incoming line */
                    dyn_inst = new MinorDynInst(decoded_inst, line_in->id);

                    /* Fetch and prediction sequence numbers originate here */
                    dyn_inst->id.fetchSeqNum = fetch_info.fetchSeqNum;
                    dyn_inst->id.predictionSeqNum = fetch_info.predictionSeqNum;
                    /* To complete the set, test that exec sequence number
                     *  has not been set */
                    assert(dyn_inst->id.execSeqNum == 0);

                    set(dyn_inst->pc, fetch_info.pc);
                    DPRINTF(Fetch, "decoder inst %s\n", *dyn_inst);

                    // Collect some basic inst class stats
                    if (decoded_inst->isLoad()) {
                        stats.loadInstructions++;
                    } else if (decoded_inst->isStore()) {
                        stats.storeInstructions++;
                    } else if (decoded_inst->isAtomic()) {
                        stats.amoInstructions++;
                    } else if (decoded_inst->isVector()) {
                        stats.vecInstructions++;
                    } else if (decoded_inst->isFloating()) {
                        stats.fpInstructions++;
                    } else if (decoded_inst->isInteger()) {
                        stats.intInstructions++;
                    }

                    stats.totalInstructions++;
                    cpu.fetchStats[tid]->numInsts++;

                    DPRINTF(Fetch, "Instruction extracted from line %s"
                        " lineWidth: %d output_index: %d inputIndex: %d"
                        " pc: %s inst: %s\n",
                        line_in->id,
                        line_in->lineWidth, output_index, fetch_info.inputIndex,
                        *fetch_info.pc, *dyn_inst);

                    /*
                     * In SE mode, it's possible to branch to a microop when
                     * replaying faults such as page faults (or simply
                     * intra-microcode branches in X86).  Unfortunately,
                     * as Minor has micro-op decomposition in a separate
                     * pipeline stage from instruction decomposition, the
                     * following advancePC (which may follow a branch with
                     * microPC() != 0) *must* see a fresh macroop.
                     *
                     * X86 can branch within microops so we need to deal with
                     * the case that, after a branch, the first un-advanced PC
                     * may be pointing to a microop other than 0.  Once
                     * advanced, however, the microop number *must* be 0
                     */
                    fetch_info.pc->uReset();

                    /* Advance PC for the next instruction */
                    decoded_inst->advancePC(*fetch_info.pc);

                    /* Predict any branches and issue a branch if
                     *  necessary */
                    auto &response = fetch_info.response;
                    if (response && response->id.lineSeqNum ==
                        dyn_inst->id.lineSeqNum) {
                        assert(response->id.fetchSeqNum == dyn_inst->id.fetchSeqNum);
                        if (!response->triedToPredict)
                            cpu.fetchStats[tid]->numBranches++;
                        dyn_inst->triedToPredict = true;
                        dyn_inst->predictedTaken = response->predictedTaken;
                        dyn_inst->predictedTarget = std::move(response->predictedTarget);
                        if (dyn_inst->predictedTaken)
                            fetch_info.havePC = false;
                        response = nullptr;
                    } else {
                        predictBranch(dyn_inst, prediction);
                    }
                } else {
                    DPRINTF(Fetch, "Inst not ready yet\n");
                }

                /* Step on the pointer into the line if there's no
                 *  complete instruction waiting */
                if (decoder->needMoreBytes()) {
                    fetch_info.inputIndex += decoder->moreBytesSize();

                DPRINTF(Fetch, "Updated inputIndex value PC: %s"
                    " inputIndex: 0x%x lineBaseAddr: 0x%x lineWidth: 0x%x\n",
                    *line_in->pc, fetch_info.inputIndex, line_in->lineBaseAddr,
                    line_in->lineWidth);
                }
            }

            if (dyn_inst) {
                /* Step to next sequence number */
                fetch_info.fetchSeqNum++;

                /* Correctly size the output before writing */
                if (output_index == 0) {
                    insts_out.resize(outputWidth);
                }
                /* Pack the generated dynamic instruction into the output */
                insts_out.insts[output_index] = dyn_inst;
                output_index++;

                /* Output MinorTrace instruction info for
                 *  pre-microop decomposition macroops */
                if (debug::MinorTrace && !dyn_inst->isFault() &&
                    dyn_inst->staticInst->isMacroop()) {
                    dyn_inst->minorTraceInst(*this);
                }
            }

            /* Remember the streamSeqNum of this line so we can tell when
             *  we change stream */
            fetch_info.lastStreamSeqNum = line_in->id.streamSeqNum;

            /* Asked to discard line or there was a branch or fault */
            if (!prediction.isBubble() || /* The remains of a
                    line with a prediction in it */
                line_in->isFault() /* A line which is just a fault */)
            {
                DPRINTF(Fetch, "Discarding all input on branch/fault\n");
                dumpAllInput(tid);
                fetch_info.havePC = false;
                line_in = NULL;
            } else if (discard_line) {
                /* Just discard one line, one's behind it may have new
                 *  stream sequence numbers.  There's a DPRINTF above
                 *  for this event */
                popInput(tid);
                fetch_info.havePC = false;
                line_in = NULL;
            } else if (fetch_info.inputIndex == line_in->lineWidth) {
                /* Got to end of a line, pop the line but keep PC
                 *  in case this is a line-wrapping inst. */
                popInput(tid);
                line_in = NULL;
            }

            if (!line_in && processMoreThanOneInput &&
                !(upperEntry && !discard_line && !dyn_inst)) {
                DPRINTF(Fetch, "Wrapping\n");
                line_in = getInput(tid);
            }
        }

        /* The rest of the output (if any) should already have been packed
         *  with bubble instructions by insts_out's initialisation */
    }
    if (tid == InvalidThreadID) {
        assert(insts_out.isBubble());
    }

    // Frontend.scanInsns runs on FQ enqueue, not on IBuf consumption.
    // A buffered compressed tail can occupy the scalar decoder while a
    // complete conditional packet enters S2. Its advance survives a WB
    // flush, even if the packet never reaches ID. Reuse that prediction
    // when consuming it, just like a pending S1 BTB response.
    if (branchPredictor.usesRocketPackets() && prediction.isBubble() &&
        !inp.outputWire->isBubble() && tid != InvalidThreadID) {
        auto &info = fetchInfo[tid];
        const auto *line = getInput(tid);
        if (line && !info.response && info.havePC && !info.inputIndex &&
            !line->isFault() && line->lineWidth == 4 &&
            line->id.lineSeqNum == inp.outputWire->id.lineSeqNum &&
            line->id.streamSeqNum == info.lastStreamSeqNum &&
            line->id.predictionSeqNum == info.predictionSeqNum &&
            line->fetchAddr == line->lineBaseAddr &&
            line->fetchAddr == info.pc->instAddr() &&
            (line->line[0] & 0x7f) == 0x63) {
            auto *decoder = cpu.getContext(tid)->getDecoderPtr();
            auto pc = std::unique_ptr<PCStateBase>(info.pc->clone());
            assert(!decoder->instReady());
            std::memcpy(decoder->moreBytesPtr(), line->line, 4);
            decoder->moreBytes(*pc, line->fetchAddr);
            auto inst = decoder->decode(*pc);
            if (inst && inst->isCondCtrl()) {
                info.response = new MinorDynInst(inst, line->id);
                info.response->id.fetchSeqNum = info.fetchSeqNum;
                set(info.response->pc, *pc);
                predictBranch(info.response, prediction);
                // The packet causing the redirect is still in the FQ.
                // Only subsequent packets belong to the killed path.
                inputBuffer[tid].front().id.predictionSeqNum =
                    info.predictionSeqNum;
            }
        }
    }
    /** Reserve a slot in the next stage and output data */
    *predictionOut.inputWire = prediction;

    /* If we generated output, reserve space for the result in the next stage
     *  and mark the stage as being active this cycle */
    if (!insts_out.isBubble()) {
        /* Note activity of following buffer */
        cpu.activityRecorder->activity();
        insts_out.threadId = tid;
        nextStageReserve[tid].reserve();
    }

    /* If we still have input to process and somewhere to put it,
     *  mark stage as active */
    for (ThreadID i = 0; i < cpu.numThreads; i++)
    {
        if (getInput(i) && nextStageReserve[i].canReserve()) {
            cpu.activityRecorder->activateStage(Pipeline::Fetch2StageId);
            break;
        }
    }

    /* Make sure the input (if any left) is pushed */
    if (!inp.outputWire->isBubble())
        inputBuffer[inp.outputWire->id.threadId].pushTail();
}

inline ThreadID
Fetch2::getScheduledThread()
{
    /* Select thread via policy. */
    std::vector<ThreadID> priority_list;

    switch (cpu.threadPolicy) {
      case enums::SingleThreaded:
        priority_list.push_back(0);
        break;
      case enums::RoundRobin:
        priority_list = cpu.roundRobinPriority(threadPriority);
        break;
      case enums::Random:
        priority_list = cpu.randomPriority();
        break;
      default:
        panic("Unknown fetch policy");
    }

    for (auto tid : priority_list) {
        if (getInput(tid) && !fetchInfo[tid].blocked) {
            threadPriority = tid;
            return tid;
        }
    }

   return InvalidThreadID;
}

bool
Fetch2::isDrained()
{
    for (const auto &info : fetchInfo)
        if (info.response)
            return false;
    for (const auto &buffer : inputBuffer) {
        if (!buffer.empty())
            return false;
    }

    return (*inp.outputWire).isBubble() &&
           (*predictionOut.inputWire).isBubble();
}

Fetch2::Fetch2Stats::Fetch2Stats(MinorCPU *cpu)
    : statistics::Group(cpu, "fetch2"),
      ADD_STAT(totalInstructions, statistics::units::Count::get(),
               "Total number of instructions successfully decoded"),
      ADD_STAT(intInstructions, statistics::units::Count::get(),
               "Number of integer instructions successfully decoded"),
      ADD_STAT(fpInstructions, statistics::units::Count::get(),
               "Number of floating point instructions successfully decoded"),
      ADD_STAT(vecInstructions, statistics::units::Count::get(),
               "Number of SIMD instructions successfully decoded"),
      ADD_STAT(loadInstructions, statistics::units::Count::get(),
               "Number of memory load instructions successfully decoded"),
      ADD_STAT(storeInstructions, statistics::units::Count::get(),
               "Number of memory store instructions successfully decoded"),
      ADD_STAT(amoInstructions, statistics::units::Count::get(),
               "Number of memory atomic instructions successfully decoded")
{
    totalInstructions.flags(statistics::total);
    intInstructions.flags(statistics::total);
    fpInstructions.flags(statistics::total);
    vecInstructions.flags(statistics::total);
    loadInstructions.flags(statistics::total);
    storeInstructions.flags(statistics::total);
    amoInstructions.flags(statistics::total);
}

void
Fetch2::minorTrace() const
{
    std::ostringstream data;

    if (fetchInfo[0].blocked)
        data << 'B';
    else
        (*out.inputWire).reportData(data);

    minor::minorTrace("inputIndex=%d havePC=%d predictionSeqNum=%d insts=%s\n",
        fetchInfo[0].inputIndex, fetchInfo[0].havePC,
        fetchInfo[0].predictionSeqNum, data.str());
    inputBuffer[0].minorTrace();
}

} // namespace minor
} // namespace gem5
