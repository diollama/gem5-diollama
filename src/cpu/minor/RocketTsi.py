"""Opt-in cache initialization for the single-hart calibration harness."""

from m5.objects.Cache import Cache
from m5.objects.ReplacementPolicies import RandomRP
from m5.params import Param


class RocketTsiRP(RandomRP):
    type = "RocketTsiRP"
    cxx_class = "gem5::minor::RocketTsiRP"
    cxx_header = "cpu/minor/rocket_tsi.hh"
    instruction = Param.Bool(False, "Use the I-cache refill selector")
    boot_rom = Param.Bool(False, "The hart fetches the waiting ROM line itself")


class RocketTsiCache(Cache):
    type = "RocketTsiCache"
    cxx_class = "gem5::minor::RocketTsiCache"
    cxx_header = "cpu/minor/rocket_tsi.hh"
    tsi_image = Param.String("Paired RTL ELF describing the host writes")
    boot_rom = Param.Bool(False, "Wait for ROM WFI and post MSIP after loading")
    replacement_policy = RocketTsiRP()
