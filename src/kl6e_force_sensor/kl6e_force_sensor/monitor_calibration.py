"""Describe the selected calibration without changing or applying its parameters."""

import math
from pathlib import Path

import numpy as np
import yaml

from ft_sensor_calibration.gravity_model import load_model


def load_monitor_context(filename, fit_variant='auto'):
    path = Path(filename).expanduser().resolve()
    model = load_model(path, fit_variant)
    payload = yaml.safe_load(path.read_text(encoding='utf-8'))
    context = dict(
        file=str(path), created_at=payload.get('created_at', '未知'),
        mass_kg=model.mass, com_sensor_mm=(1000*model.center).tolist(),
        base_frame=payload['source_parameters']['base_frame'],
        sensor_frame=model.sensor_frame, online_use_ready=bool(payload.get('online_use_ready', False)),
        axis_rotation_deg=float(np.degrees(np.arccos(np.clip(
            (np.trace(model.axis_rotation)-1)/2, -1., 1.)))),
        metrics={}, report_note='',
    )
    report = payload
    if payload.get('report_file'):
        report_path = Path(payload['report_file']).expanduser()
        if not report_path.is_absolute():
            report_path = path.parent/report_path
        try:
            report = yaml.safe_load(report_path.read_text(encoding='utf-8'))
        except (OSError, yaml.YAMLError):
            report = None
            context['report_note'] = '拟合报告不可用，误差未显示'
        if report is not None and (
                not isinstance(report, dict)
                or report.get('source_sha256') != payload.get('source_sha256')):
            report = None
            context['report_note'] = '报告与参数来源不一致，误差未显示'
    if isinstance(report, dict):
        fit = report.get('document_fit' if model.variant == 'document_fit' else model.variant, {})
        if isinstance(fit, dict) and 'force' in fit and 'torque' in fit:
            # A report for a prior bias update must not describe edited parameters.
            expected = (('mass_kg', model.mass), ('bias_force_N', model.force_bias),
                        ('bias_torque_Nm', model.torque_bias)) if model.variant == 'document_fit' else ()
            matches = all(key in fit and np.allclose(fit[key], value, atol=1e-10, rtol=1e-10)
                          for key, value in expected)
            values = {name: fit[name].get('vector_rmse') for name in ('force', 'torque')}
            if matches and all(isinstance(v, (int, float)) and math.isfinite(v) and v >= 0
                               for v in values.values()):
                context['metrics'] = values
            else:
                context['report_note'] = '报告误差与当前参数不匹配或无效，误差未显示'
    return model.sensor_frame, context
