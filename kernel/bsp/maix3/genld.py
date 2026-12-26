import os
import rtconfig
import subprocess
import building

def _check_msh_config_fresh(output):
    if not (building.GetDepend('RT_USING_MSH') and building.GetDepend('FINSH_USING_SYMTAB')):
        return
    if building.GetDepend('MSH_USING_BUILT_IN_COMMANDS'):
        return

    config_path = os.path.join(os.path.dirname(os.path.abspath(output)), '.config')
    if os.path.isfile(config_path):
        with open(config_path, 'r') as f:
            for line in f:
                if line.strip() == '# CONFIG_MSH_USING_BUILT_IN_COMMANDS is not set':
                    return

    raise RuntimeError(
        'Stale rtconfig.h/.config: RT_USING_MSH is enabled, but '
        'MSH_USING_BUILT_IN_COMMANDS is missing. Regenerate .config and '
        'rtconfig.h (run defconfig.py and scons --useconfig=.config, or '
        'remove .parse_config) so built-in commands are not discarded.'
    )


def genld(input, output):
    if rtconfig.PLATFORM == 'gcc':
        _check_msh_config_fresh(output)

        gcc_cmd = os.path.join(rtconfig.EXEC_PATH, rtconfig.CC)

        # Kconfig uses uppercase names; the shell registers lowercase aliases.
        prefix = 'MSH_CMD_'
        sections = ['FSymTab.__cmd_' + key[len(prefix):].lower()
                    for key in sorted(building.BuildOptions)
                    if key.startswith(prefix) and building.GetDepend(key)]
        keep = 'KEEP(*(%s))' % ' '.join(sections) if sections else ''
        subprocess.run([gcc_cmd, '-E', '-P', '-x', 'c', '-DMSH_KEEP_COMMANDS=' + keep,
                        input, '-o', output], check=True)

        print('Generate ld done.')
