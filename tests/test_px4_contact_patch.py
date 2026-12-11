"""Exercise the firmware contact predicate using the host C++ compiler."""
from pathlib import Path
import shutil
import subprocess

import pytest


def test_firmware_contact_predicate(tmp_path):
    compiler = shutil.which('clang++') or shutil.which('g++')
    if compiler is None:
        pytest.skip('C++ compiler required for firmware predicate test')
    patch = (Path(__file__).resolve().parents[1] /
             'config/px4/patches/tvc-contact-v1.17.0.patch').read_text()
    section = patch.split('+++ b/src/lib/tvc_contact/TvcContact.hpp\n', 1)[1]
    section = section.split('diff --git ', 1)[0]
    header = '\n'.join(line[1:] for line in section.splitlines() if line.startswith('+'))
    (tmp_path / 'TvcContact.hpp').write_text(header + '\n')
    source = tmp_path / 'contact.cpp'
    source.write_text(r'''
#include "TvcContact.hpp"
#include <cassert>
#include <initializer_list>
#include <limits>

struct Outputs {
    uint64_t timestamp = 2000000;
    unsigned noutputs = 6;
    float output[6] = {1000, 1000, 0, 0, 1524, 1525};
};
struct Range {
    uint64_t timestamp = 2000000;
    int orientation = 25;
    int mode = 1;
    int signal_quality = 100;
    float min_distance = 0.02f;
    float max_distance = 4.f;
    float current_distance = 0.1f;
};
bool contact(Outputs output = {}, Range range = {}) {
    return tvc_contact::confirmed(2000000, output, range, 1100.f, 0.15f);
}
int main() {
    assert(contact());
    Outputs output;
    Range range;
    // Recorded airborne PWM must fail even if a sensor incorrectly reports near ground.
    output.output[0] = 1760; output.output[1] = 1783;
    assert(!contact(output));
    for (int motor = 0; motor < 2; ++motor) {
        for (float value : {999.f, 1101.f, 2000.f,
                            std::numeric_limits<float>::quiet_NaN(),
                            std::numeric_limits<float>::infinity()}) {
            output = {}; output.output[motor] = value;
            assert(!contact(output));
        }
    }
    output = {}; output.noutputs = 1; assert(!contact(output));
    for (uint64_t stamp : {uint64_t(0), uint64_t(1699999), uint64_t(2000001)}) {
        output = {}; output.timestamp = stamp; assert(!contact(output));
        range = {}; range.timestamp = stamp; assert(!contact({}, range));
    }
    output = {}; output.timestamp = 1700000; assert(contact(output));
    range = {}; range.timestamp = 1700000; assert(contact({}, range));
    for (int orientation : {0, 24, 100}) {
        range = {}; range.orientation = orientation; assert(!contact({}, range));
    }
    range = {}; range.mode = 2; assert(!contact({}, range));
    for (int quality : {-1, 0, 101}) {
        range = {}; range.signal_quality = quality; assert(!contact({}, range));
    }
    for (float distance : {-1.f, 0.01f, 0.151f, 5.f,
                           std::numeric_limits<float>::quiet_NaN(),
                           std::numeric_limits<float>::infinity()}) {
        range = {}; range.current_distance = distance; assert(!contact({}, range));
    }
    range = {}; range.min_distance = -1; assert(!contact({}, range));
    range = {}; range.max_distance = range.min_distance; assert(!contact({}, range));
    assert(!tvc_contact::confirmed(2000000, Outputs{}, Range{}, 2000.f, 0.15f));
    assert(!tvc_contact::confirmed(2000000, Outputs{}, Range{}, 1100.f, 1.f));
    assert(!tvc_contact::fresh(2000000, 0));
    assert(tvc_contact::fresh(2000000, 1000000, 1500000));
    assert(!tvc_contact::fresh(2000000, 499999, 1500000));
}
''')
    executable = tmp_path / 'contact'
    subprocess.run([compiler, '-std=c++14', '-Wall', '-Wextra', '-Werror',
                    str(source), '-o', str(executable)], check=True)
    subprocess.run([str(executable)], check=True)
