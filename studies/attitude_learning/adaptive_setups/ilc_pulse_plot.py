"""Plot-only mechanism view of all four frozen repeated-pulse cases."""
import numpy as np
import pandas as pd
from . import ilc_study as study


def main():
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    folder = study.OUT/'repeatable_pulse'
    protocol = study.read(folder/'protocol.json')
    inputs = {}
    fig, axes = plt.subplots(2, 4, figsize=(18, 7), constrained_layout=True)
    for column, task in enumerate(protocol['cases']):
        base_path = folder/task['id']/'repeatable_query0_eso_nominal_ff.csv'
        ilc_path = folder/task['id']/'repeatable_query0_eso_ilc.csv'
        base, learned = pd.read_csv(base_path), pd.read_csv(ilc_path)
        for path in (base_path, ilc_path): inputs[str(path.relative_to(folder))] = study.sha(path)
        axes[0, column].plot(base.t_s, base.pointing_error_deg, color='#e28728', label='ESO + nominal FF')
        axes[0, column].plot(learned.t_s, learned.pointing_error_deg, color='#168e69', label='+ learned increment')
        axes[1, column].plot(base.t_s, np.degrees(learned.correction_x_rad-base.correction_x_rad), label='x increment')
        axes[1, column].plot(base.t_s, np.degrees(learned.correction_y_rad-base.correction_y_rad), label='y increment')
        for ax in axes[:, column]:
            ax.axvspan(task['pulse_start_s'], task['pulse_start_s']+.15, color='#999999', alpha=.3)
            ax.set_xlim(2., 12.); ax.grid(alpha=.2)
        axes[0, column].set_title(task['source_case']+'\n'+f"{task['pulse_Nm']:.2f} N m for 0.15 s")
        axes[1, column].set_xlabel('Time (s)'); axes[0, column].legend(fontsize=8)
        axes[1, column].legend(fontsize=8)
    axes[0, 0].set_ylabel('Original-reference error (deg)')
    axes[1, 0].set_ylabel('Learned reference increment (deg)')
    fig.suptitle('Frozen after four prior trials; grey pulse timing shown only for interpretation, unavailable to learner preview')
    fig.savefig(folder/'anticipation.png', dpi=160); plt.close(fig)
    study.dump(folder/'anticipation_receipt.json', dict(inputs_sha256=inputs,
        figure_sha256=study.sha(folder/'anticipation.png'), original_query=0,
        selection='All four predeclared cases, first predeclared query; no result-based example selection.'))


if __name__ == '__main__': main()
