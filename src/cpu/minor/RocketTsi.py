# Copyright (c) 2026 Jung Youngshin
# All rights reserved.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are
# met: redistributions of source code must retain the above copyright
# notice, this list of conditions and the following disclaimer;
# redistributions in binary form must reproduce the above copyright
# notice, this list of conditions and the following disclaimer in the
# documentation and/or other materials provided with the distribution;
# neither the name of the copyright holders nor the names of its
# contributors may be used to endorse or promote products derived from
# this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
# "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
# LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR
# A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT
# OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
# SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT
# LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
# DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY
# THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
# (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
# OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

"""Rocket coherence domain and optional single-hart TSI initialization."""

from m5.objects.Cache import Cache
from m5.objects.ReplacementPolicies import RandomRP
from m5.objects.XBar import L2XBar
from m5.params import Param, RequestPort, VectorParam
from m5.SimObject import PyBindMethod


class RocketProbeDomain(L2XBar):
    """Hold conflicting probes while a Rocket data cache owns a grant."""

    type = "RocketProbeDomain"
    cxx_header = "cpu/minor/rocket_tsi.hh"
    cxx_class = "gem5::minor::RocketProbeDomain"
    cxx_exports = [PyBindMethod("restart")]
    caches = VectorParam.RocketDCache([], "Rocket data caches on this bus")


class RocketTsiRP(RandomRP):
    """Rocket I-cache or inclusive directory selector, with or without TSI."""

    type = "RocketTsiRP"
    cxx_class = "gem5::minor::RocketTsiRP"
    cxx_header = "cpu/minor/rocket_tsi.hh"
    cxx_exports = [PyBindMethod("restart")]
    instruction = Param.Bool(False, "Use the I-cache refill selector")
    initial_state = Param.UInt16(1, "Initial nonzero replacement LFSR")


class RocketL2Cache(Cache):
    type = "RocketL2Cache"
    cxx_class = "gem5::minor::RocketL2Cache"
    cxx_header = "cpu/minor/rocket_tsi.hh"
    cxx_exports = [PyBindMethod("hold")]
    clean_copies = Param.Bool(False, "Keep L2 dirty ownership on shared reads")


class RocketTsiCache(RocketL2Cache):
    """Shared Rocket L2. Host loading and polling are optional."""

    type = "RocketTsiCache"
    cxx_class = "gem5::minor::RocketTsiCache"
    cxx_header = "cpu/minor/rocket_tsi.hh"
    cxx_exports = [PyBindMethod("htifCommand"), PyBindMethod("resumeHtif")]
    poll_port = RequestPort("Coherent TSI Get path on the shared L2 bus")
    tohost = Param.Addr(0, "HTIF mailbox from the loaded ELF, zero disables polling")
    tsi_image = Param.String("", "Paired RTL ELF; empty disables host loading")
    boot_rom = Param.Bool(False, "Wait for ROM WFI and post MSIP after loading")
    replacement_policy = RocketTsiRP()
