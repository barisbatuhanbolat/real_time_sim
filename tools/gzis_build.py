#!/usr/bin/env python3
"""Build a minimal GzIS project (.pack) for any GzIS BSP product, without the TGO IDE.

Produces the same three objects the IDE builds for a new project and packs them
with the product's post_linker:

  <name>_Image.elf          kernel: the BSP's default components + bspUserFile.c
  <name>_AS0.elf            one POSIX process (hello world, or --app sources)
  <name>_Configuration.elf  osconfig.c / face.c generated from the BSP's
                            osconfig.json defaults, linked at DOWNLOAD_START - 1 MiB

Everything is derived from the BSP plugin (integrationData/tgo/*.json and
integrationData/gzis/*.ld); the cross compiler and post_linker are taken from
the TGO product's plugins directory.  Windows host (the toolchains are Cygwin
builds started from a Windows Python).

  python tools/gzis_build.py --bsp D:/TGO/plugins/GzIS-int_desktopintel_... --out build/packs/desk
  build/release/rtos_sim config_x86.json --kernel=build/packs/desk/desk.pack --bsp_config.profile=desktop
"""
import argparse
import datetime
import glob
import json
import os
import re
import shutil
import subprocess
import sys

BSP_USER_FILE = r'''/**
 * @file bspUserFile.c
 */

#include "gzisTypes.h"
#include "gzisHooks.h"

#define BSP_INIT_USER_PRIORITY 10
extern gzis_status_gt bsp_init_user_hook(void);

GZIS_ATTACH_FUNC_AT_HOOK_POINT(INIT_MAINTASK_PRE, bsp_init_user_hook, BSP_INIT_USER_PRIORITY);

gzis_status_gt bsp_init_user_hook(void)
{
    return ERR_NO_ERROR;
}
'''

HELLO = r'''#include <stdio.h>

int main(void) {
    printf("Hello from %s.\n\r", "@BSP@");
    return 0;
}
'''

# FACE module of a new project with one process (IDE default HM tables)
FACE = r'''#include "gzisConfig.h"
#include "gzisIPC.h"

conf_hm_multiprocess_gt errorMultiProcessActions_1[] = {{HM_PROCESS, HM_MODULE_SHUTDOWN},
                                                        {HM_PROCESS, HM_MODULE_SHUTDOWN},
                                                        {HM_PROCESS, HM_MODULE_SHUTDOWN},
                                                        {HM_PROCESS, HM_MODULE_SHUTDOWN},
                                                        {HM_PROCESS, HM_MODULE_SHUTDOWN},
                                                        {HM_PROCESS, HM_MODULE_SHUTDOWN},
                                                        {HM_MODULE, HM_MODULE_SHUTDOWN},
                                                        {HM_MODULE, HM_MODULE_SHUTDOWN},
                                                        {HM_PROCESS, HM_MODULE_SHUTDOWN},
                                                        {HM_PROCESS, HM_MODULE_SHUTDOWN}};

conf_hm_multiprocess_table_gt multiProcessHMTables[] = {{0, "Multi Process HM Table", errorMultiProcessActions_1}};

conf_hm_process_action_gt errorProcessActions_pr1[] = {{HM_PROCESS, HM_PROCESS_SHUTDOWN},
                                                       {HM_PROCESS, HM_PROCESS_SHUTDOWN},
                                                       {HM_PROCESS, HM_PROCESS_SHUTDOWN},
                                                       {HM_PROCESS, HM_PROCESS_SHUTDOWN},
                                                       {HM_PROCESS, HM_PROCESS_SHUTDOWN},
                                                       {HM_PROCESS, HM_PROCESS_SHUTDOWN},
                                                       {HM_PROCESS, HM_PROCESS_SHUTDOWN},
                                                       {HM_PROCESS, HM_PROCESS_SHUTDOWN}};

conf_process_gt processes[] = {{"@PROCESS@",1,0, 0, NULL,NULL, {0, errorProcessActions_pr1}}};

conf_module_gt face_module_config = {1,
                                {
                                /*OS_INIT            OS_EXECUTION*/
                                {HM_MODULE_UNDEFINED, HM_MODULE_UNDEFINED},  /*Deadline Missed*/
                                {HM_MODULE_SHUTDOWN, HM_MODULE_RESET},       /*Application Error*/
                                {HM_MODULE_SHUTDOWN, HM_MODULE_RESET},       /*Numeric Error*/
                                {HM_MODULE_SHUTDOWN, HM_MODULE_RESET},       /*Illegal Request*/
                                {HM_MODULE_SHUTDOWN, HM_MODULE_RESET},       /*Stack Overflow*/
                                {HM_MODULE_SHUTDOWN, HM_MODULE_RESET},       /*Memory Violation*/
                                {HM_MODULE_SHUTDOWN, HM_MODULE_RESET},       /*Hardware Fault*/
                                {HM_MODULE_SHUTDOWN, HM_MODULE_RESET},       /*Power Fail*/
                                {HM_MODULE_SHUTDOWN, HM_MODULE_RESET},       /*OS Report*/
                                {HM_MODULE_RECORD_MESSAGE, HM_MODULE_RECORD_MESSAGE}},  /*OS Log Message*/
                               processes,
                                {0,0, NULL, NULL},
                                {1, multiProcessHMTables}@MODULE_ID@
};
'''

NETWORK = r'''
/* Base Configuration For Stack stack0 */
const arp_static_entry_gt static_arp_entries_stack0[] = {};
ntw_base_config_gt stack0_base_config = {
    .stack_name = "stack0",
    .is_enable = TRUE,
    .stack_type = SHARED_STACK,
    .socket_num = 32,
    .static_arp_entry = static_arp_entries_stack0,
    .static_arp_entry_num = sizeof(static_arp_entries_stack0) / sizeof(static_arp_entries_stack0[0]),
};
int4_gt stack0_active_part_list[] = {0};
ntw_task_config_gt stack0_task_config = {
    .priority = 254,
    .task_core_id = 0,
    .active_part_list = stack0_active_part_list,
    .active_part_list_size = sizeof(stack0_active_part_list) / sizeof(stack0_active_part_list[0]),
    .task_part = 0,
};
ntw_stack_config_gt stack0_config = { .base_config = &stack0_base_config, .task_config = &stack0_task_config };
ntw_stack_config_gt* stack_config_list[] = { &stack0_config };
const ntw_config_gt net_config_xml = {
    .net_stack_list = stack_config_list,
    .net_stack_num = sizeof(stack_config_list) / sizeof(stack_config_list[0])
};

net_end_dev_config_gt stack0_end_group0_device0 = {
    .name = "@END_DEVICE@", .budget = 256, .zero_copy = 0, .rx_buff_num = 1024, .rx_buff_len = 2048,
    .tx_buff_num = 64, .mtu = 1500, .id = 0, .ip = "10.0.2.15", .gw = "10.0.2.2",
    .netmask = "255.255.255.0", .mac = "52:54:00:12:34:56", .rx_copy_mode = "NET_IF_COPY_MODE_DEFAULT",
    .eth_is_assigned = TRUE, .factory_mac_enable = FALSE, .promisc_enable = FALSE
};
net_end_dev_config_gt* stack0_end_group0_device[] = { &stack0_end_group0_device0 };
end_group_config_gt stack0_end_group0 = {
    .name = "end_group0", .part_id = 0, .work_mode = ETH_END_POLL_MODE, .priority = 254,
    .poll_period = 2500, .end_core_id = 0, .end_device_list = stack0_end_group0_device,
    .end_device_num = sizeof(stack0_end_group0_device) / sizeof(stack0_end_group0_device[0])
};
end_group_config_gt* end_group_list[] = { &stack0_end_group0 };
const end_config_gt end_config = {
    .end_group_list = end_group_list,
    .end_group_num = sizeof(end_group_list) / sizeof(end_group_list[0])
};
'''

IDE_CFLAGS = ['-O2', '-g', '-Wall', '-fcommon', '-finput-charset=UTF-8']


def die(msg):
    sys.exit('gzis_build: ' + msg)


class Toolchain:
    def __init__(self, plugins, info):
        local = info['compiler_local_path']
        dirs = sorted(glob.glob(os.path.join(plugins, f'Cygwin-{local}_*')))
        if not dirs:
            die(f'cross toolchain Cygwin-{local}_* not found in {plugins}')
        self.bin = os.path.join(dirs[-1], 'bin').replace('\\', '/')
        self.prefix = info['cross_compiler_prefix']
        self.gcc = f'{self.bin}/{self.prefix}-gcc.exe'
        pl = sorted(glob.glob(os.path.join(plugins, 'gis.toolchain.post_linker_*', 'post_linker.exe')))
        if not pl:
            die('post_linker.exe not found')
        self.post_linker = pl[-1].replace('\\', '/')

    def run(self, cmd, cwd, verbose):
        if verbose:
            print('+', ' '.join(cmd))
        if cmd[0] == self.gcc:
            # The Cygwin runtime mangles \" on a Windows command line: pass the
            # arguments in a response file, single-quoting the ones with quotes.
            with open(os.path.join(cwd, 'args.rsp'), 'w', newline='\n') as f:
                f.write('\n'.join(f"'{a}'" if re.search(r'[\s"]', a) else a for a in cmd[1:]) + '\n')
            cmd = [self.gcc, '@args.rsp']
        r = subprocess.run(cmd, cwd=cwd, capture_output=True, text=True)
        if r.returncode != 0:
            sys.stderr.write(r.stdout + r.stderr)
            die(f'command failed: {os.path.basename(cmd[0])} (exit {r.returncode}) in {cwd}')
        out = (r.stdout + r.stderr).strip()
        if out and verbose:
            print(out)
        return r.stdout


def resolve_components(integ, extra_groups, drop_groups):
    comps = {f"{c['component_group_name']}/{c['name']}": c for c in integ['components']}
    names = []
    for g in integ['logical_groups']:
        on = (not g['optional'] or g['optional_default'] or g['key'] in extra_groups) and g['key'] not in drop_groups
        if not on:
            continue
        for s in g['swc_list']:
            if s not in comps:
                die(f'component {s} of group {g["key"]} is not in the integration data')
            if s not in names:
                names.append(s)
    return [comps[n] for n in names]


def generate_osconfig(osj, headers_extra, network, end_device):
    sections = list(osj.keys())

    def attrs(sec):
        return {k: v for k, v in osj[sec].items() if isinstance(v, dict)}

    def instances(sec):   # DEFAULT -> one default instance, TRUE -> none, FALSE -> the single section
        return 1 if osj[sec].get('isAppendable', 'FALSE') in ('DEFAULT', 'FALSE') else 0

    def alive(sec):
        p = osj[sec].get('hasParent')
        while p and p != 'NO':
            if p not in osj or instances(p) == 0:
                return False
            p = osj[p].get('hasParent')
        return True

    def subst(tpl, values, count=None):
        for k, v in values.items():
            tpl = tpl.replace(f'${k}$', v)
        if count is not None:
            tpl = tpl.replace('$COUNT$', str(count))
        return re.sub(r'\$[A-Za-z_@]+\$', '0', tpl)

    headers = []
    for sec in sections:
        h = osj[sec].get('relatedHeaders')
        if h and h != 'NONE':
            headers += [x for x in h.split(',') if x and x not in headers]
    headers += [x for x in headers_extra if x not in headers]

    body = []
    for sec in sections:
        meta = osj[sec]
        if meta.get('isSectionWriteToC') == 'FALSE' or not alive(sec):
            continue
        body.append(f"/*{meta.get('labelName', sec)}*/\n")
        vals = {k: str(v.get('default', '')) for k, v in attrs(sec).items()}
        for k, v in attrs(sec).items():
            cc = v.get('CCode', 'NONE')
            if cc and cc != 'NONE':
                body.append(subst(cc, {'VALUE': vals[k], 'FTPSTYLETABLE': '{"gis_admin 123456"}'}))
        cc = meta.get('CCode', 'NONE')
        if cc and cc != 'NONE' and 'array->' in cc:
            m = re.match(r'array->(.*?)count->(.*?)irregular->(.*)$', cc, re.S)
            arr, cnt, irr = m.group(1), m.group(2), m.group(3)
            n = instances(sec)
            if arr.strip() not in ('', 'NONE'):
                head, elem = arr.split('=', 1)
                elem = elem.strip().rstrip(';').strip()
                items = ''.join(subst(elem, vals) + ',' for _ in range(n))
                body.append(f'{head.rstrip()} = {{{items}}};\n')
            if cnt.strip() not in ('', 'NONE'):
                body.append(subst(cnt, vals, n).rstrip() + '\n')
            if irr.strip() not in ('', 'NONE'):
                body.append(subst(irr, vals, n))
        body.append('\n')

    text = ''.join(f'#include "{h}"\n' for h in headers) + '\n/* Core Configuration */\n'
    if network:
        text += NETWORK.replace('@END_DEVICE@', end_device)
    return text + '\n' + ''.join(body) + '\nconst bool_gt is_monolith = TRUE;\n'


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--bsp', required=True, help='BSP plugin directory (GzIS-...)')
    ap.add_argument('--out', required=True, help='output directory (recreated)')
    ap.add_argument('--name', help='project name (default: output directory name)')
    ap.add_argument('--plugins', help='TGO plugins directory (default: parent of --bsp)')
    ap.add_argument('--app', nargs='*', default=[], help='C sources of the process (default: hello world)')
    ap.add_argument('--with-group', action='append', default=[], help='also enable an optional logical group (SLG-n)')
    ap.add_argument('--without-group', action='append', default=[], help='disable a default logical group (SLG-n)')
    ap.add_argument('--end-device', help='network device the stack uses (default: the BSP setting, e.g. /dev/e1000#0 or /dev/igb0)')
    ap.add_argument('--kernel-obj', action='append', default=[],
                    help='extra relocatable object linked into the image (e.g. a driver .elf from another BSP)')
    ap.add_argument('-v', '--verbose', action='store_true')
    a = ap.parse_args()

    bsp = os.path.abspath(a.bsp).replace('\\', '/')
    plugins = os.path.abspath(a.plugins or os.path.dirname(bsp)).replace('\\', '/')
    out = os.path.abspath(a.out).replace('\\', '/')
    name = a.name or os.path.basename(out)
    integ = json.load(open(f'{bsp}/integrationData/tgo/tgo_integration.json'))
    osj = json.load(open(f'{bsp}/integrationData/tgo/osconfig.json'))
    gzis_ld = f'{bsp}/integrationData/gzis'
    tc = Toolchain(plugins, integ['compiler_information'][0])
    bsp_name = integ['platform_information']['bsp']

    def locate(f):
        for d in ('bin/eocDev', 'bin/eoc'):
            if os.path.exists(f'{bsp}/{d}/{f}'):
                return f'{bsp}/{d}/{f}'
        die(f'{f} is listed by the integration data but missing from {bsp}/bin')

    def expand(p):
        return p.replace('${NONCERT_INCLUDE_BASE_DIR}', f'{bsp}/bin/eocDev/inc').replace('${INCLUDE_BASE_DIR}', f'{bsp}/bin/eoc/inc')

    kernel_elfs, kernel_objs, kernel_libs, user_objs, user_libs = [], [], [], [], []
    incs = {'kernel': [], 'user': []}
    comps = resolve_components(integ, a.with_group, a.without_group)
    for c in comps:
        for space in ('kernel', 'user'):
            incs[space] += [expand(p) for p in c['public_include_paths'].get(space, []) if expand(p) not in incs[space]]
        for p in c['provides']:
            f = p['output_name']
            kind = (p['space'], os.path.splitext(f)[1])
            if kind == ('kernel', '.elf'):
                kernel_elfs.append(locate(f))
            elif kind == ('kernel', '.o'):
                kernel_objs.append(locate(f))
            elif kind == ('kernel', '.a'):
                kernel_libs.append('-l' + f[3:-2])
            elif kind == ('user', '.o'):
                user_objs.append(locate(f))
            elif kind == ('user', '.a'):
                user_libs.append('-l' + f[3:-2])
    kernel_elfs = list(dict.fromkeys(kernel_elfs))
    names = {c['name'] for c in comps}
    network = 'corestackpse' in names

    # sources
    if os.path.exists(out):
        shutil.rmtree(out)
    for d in ('Image', 'AS0', 'Configuration'):
        os.makedirs(f'{out}/{d}')
    open(f'{out}/Image/bspUserFile.c', 'w').write(BSP_USER_FILE)
    apps = []
    if a.app:
        for s in a.app:
            shutil.copy(s, f'{out}/AS0/')
            apps.append(os.path.basename(s))
    else:
        open(f'{out}/AS0/{name}_AS0.c', 'w').write(HELLO.replace('@BSP@', bsp_name))
        apps.append(f'{name}_AS0.c')

    end_device = a.end_device or str(osj.get('BUILTIN_END_DEVICE', {}).get('BUILTIN_END_DEVICE_NAME', {}).get('default', '/dev/e1000#0'))
    open(f'{out}/Configuration/osconfig.c', 'w').write(
        generate_osconfig(osj, [h for h in ('serialDev.h', 'boardConfigDevMode.h')
                                if glob.glob(f'{bsp}/bin/*/inc/kernel/*/{h}')], network, end_device))
    # FACE module: 2636 kernels also carry the module id / name / version
    gzis_config = glob.glob(f'{bsp}/bin/eocDev/inc/kernel/*/gzisConfig.h') + glob.glob(f'{bsp}/bin/eoc/inc/kernel/*/gzisConfig.h')
    has_module_id = any('module_id;' in open(h).read() for h in gzis_config)
    module = f',\n                                1, "Module 1", "{datetime.date.today():%d.%m.%Y}"' if has_module_id else ''
    open(f'{out}/Configuration/face.c', 'w').write(FACE.replace('@PROCESS@', f'{name}_AS0').replace('@MODULE_ID@', module))

    flags = integ['flags']
    inc = ['-I' + p for p in incs['kernel'] + incs['user']]
    lib_dirs = [f'-L{bsp}/bin/eoc', f'-L{bsp}/bin/eocDev']
    v = a.verbose

    # Image
    tc.run([tc.gcc] + inc + IDE_CFLAGS + flags['kernel']['cflags'].split() + ['-c', '-o', 'bspUserFile.o', 'bspUserFile.c'],
           f'{out}/Image', v)
    shutil.copy(f'{gzis_ld}/ram_MP.ld', f'{out}/Image/{bsp_name}_ram.ld')
    tc.run([tc.gcc, '-nostartfiles', '-nodefaultlibs'] + lib_dirs + ['-T', f'{bsp_name}_ram.ld', '-Wl,-Map=output.map',
           '-o', f'{name}_Image.elf'] + kernel_elfs + [os.path.abspath(o).replace(os.sep, '/') for o in a.kernel_obj] +
           ['bspUserFile.o'] + kernel_objs +
           ['-Wl,--start-group'] + kernel_libs + ['-Wl,--end-group'], f'{out}/Image', v)

    # AS0
    objs = []
    for s in apps:
        o = os.path.splitext(s)[0] + '.o'
        tc.run([tc.gcc] + inc + IDE_CFLAGS + flags['user']['cflags'].split() + ['-c', '-o', o, s], f'{out}/AS0', v)
        objs.append(o)
    shutil.copy(f'{gzis_ld}/usr_proc.ld', f'{out}/AS0/{bsp_name}_AddressSpace.ld')
    tc.run([tc.gcc, '-nostartfiles', '-nodefaultlibs', '-Wl,-z,max-page-size=4096'] + lib_dirs +
           ['-T', f'{bsp_name}_AddressSpace.ld', '-Xlinker', '--defsym=STACK_SIZE=0x100000', '-Xlinker', '--defsym=HEAP_SIZE=0x100000',
            '-o', f'{name}_AS0.elf'] + objs + user_objs + ['-Wl,--start-group'] + user_libs + ['-Wl,--end-group'], f'{out}/AS0', v)

    # Configuration: the IDE links the table 1 MiB below the download area
    m = re.search(r'DOWNLOAD_START\s*=\s*DEFINED\(DOWNLOAD_START\)\s*\?\s*DOWNLOAD_START\s*:\s*(0x[0-9A-Fa-f]+)',
                  open(f'{gzis_ld}/ram_MP.ld').read())
    if not m:
        die('DOWNLOAD_START not found in ram_MP.ld')
    config_addr = int(m.group(1), 16) - 0x100000
    for s in ('osconfig', 'face'):
        tc.run([tc.gcc] + inc + IDE_CFLAGS + flags['user']['cflags'].split() + ['-c', '-o', f'{s}.o', f'{s}.c'],
               f'{out}/Configuration', v)
    tc.run([tc.gcc, '-nostartfiles', '-nodefaultlibs', '-Wl,-z,max-page-size=4096', '-T', f'{gzis_ld}/configuration_items.ld',
            '-Xlinker', f'--defsym=CONFIGTABLE_START_ADDR={config_addr:#x}', '-o', f'{name}_Configuration.elf',
            'osconfig.o', 'face.o'], f'{out}/Configuration', v)

    # pack
    cores = re.search(r'-DBSP_CORE_COUNT=(\d+)', flags['user']['cflags'])
    affinity = 2 if cores and int(cores.group(1)) > 1 else 1
    ini = f'''[packHeader]
packType=1
numberOfObjects=3
arincProcess=false

[object_0]
elfHostPath={out}/Image/{name}_Image.elf
objectType=1
autoStart=
argc=
argv=
schedPolicy=
environ=
schedParam_priority=

[object_1]
elfHostPath={out}/AS0/{name}_AS0.elf
objectType=3
autoStart=true
dynamicLinkerEnable=false
schedPolicy=SCHED_RR
cpuAffinity={affinity}
schedParam_priority=20
argc=1
argv={name}_AS0
mainThread_stackPageCount=65536
mainThread_stackGuardPageCount=32768
mainThread_kStackPageCount=16384
environ=

[object_2]
elfHostPath={out}/Configuration/{name}_Configuration.elf
objectType=7
'''
    open(f'{out}/configuration.ini', 'w').write(ini)
    log = tc.run([tc.post_linker, f'{out}/configuration.ini', '2', f'{out}/{name}.pack'], out, v)
    entry = re.search(r'PACK file:\s*(0x[0-9a-fA-F]+)', log)
    print(f'{out}/{name}.pack  ({os.path.getsize(f"{out}/{name}.pack")} bytes, {len(kernel_elfs)} kernel components, '
          f'entry {entry.group(1) if entry else "?"}, config table {config_addr:#x})')


if __name__ == '__main__':
    main()
