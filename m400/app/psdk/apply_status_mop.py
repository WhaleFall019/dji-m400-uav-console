"""Add the M400 status-only MOP channel to the existing PSDK process."""

from pathlib import Path
import shutil
import sys

from apply_simulator import edit


def apply(root):
    header = 'module/mop/MopCommandServer.h'
    source = 'module/mop/MopCommandServer.cc'
    edit(root, header, '#include "dji_mop_channel.h"', '#include "dji_mop_channel.h"\n#include "mop/UavStatusMop.h"')
    edit(root, header, '  T_DjiMopChannelHandle listenCn_', '  UavStatusMop uavStatus_;\n  T_DjiMopChannelHandle listenCn_')
    edit(root, source, '      MAICRO_INFO("mop channel init success");',
         '      MAICRO_INFO("mop channel init success");\n'
         '      if (!uavStatus_.Start()) MAICRO_WARN("UAV status MOP channel unavailable");')
    edit(root, source, '    acceptThread_->join();\n  }\n}',
         '    acceptThread_->join();\n  }\n  uavStatus_.Stop();\n}')
    for name in ('UavStatusMop.h', 'UavStatusMop.cc'):
        shutil.copy2(Path(__file__).with_name(name), root / 'module/mop' / name)


if __name__ == '__main__':
    apply(Path(sys.argv[1]))
