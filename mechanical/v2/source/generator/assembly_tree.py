"""FreeCAD tree for the installed robot. Keep construction groups intact for analysis."""

# Index ranges refer to the original construction compounds, in installed coordinates.
SPLITS = {
    'Base': {
        'LeftWheel': [0], 'LeftMotor': [1], 'LeftHub': [2],
        'RightWheel': [3], 'RightMotor': [4], 'RightHub': [5],
        'RightMotorPlate': [6], 'LeftMotorPlate': [7],
        'LowerJointHardware': range(8, 16),
        'MotorTub': [16], 'MotorRetainer': [17],
        'RightRetainerHardware': range(18, 22), 'LeftRetainerHardware': range(22, 26),
        'LeftMotorScrews': range(26, 34), 'LeftPlateHardware': range(34, 40),
        'RightMotorScrews': range(40, 48), 'RightPlateHardware': range(48, 54),
        'LeftWheelHardware': range(54, 57), 'RightWheelHardware': range(57, 60),
    },
    'Switch': {'Switch': [0], 'RockerKeeper': [1], 'SwitchHardware': range(2, 10)},
}

TREE = {
    'Drive': {
        'Wheels': {
            'Left wheel assembly': 'LeftWheel LeftHub LeftWheelHardware',
            'Right wheel assembly': 'RightWheel RightHub RightWheelHardware',
        },
        'Motor plates': 'LeftMotorPlate RightMotorPlate',
        'Motors': 'LeftMotor RightMotor',
        'Motor housing': 'MotorTub MotorRetainer',
        'Drive fasteners': 'LeftPlateHardware RightPlateHardware LeftMotorScrews RightMotorScrews '
                           'LeftRetainerHardware RightRetainerHardware LowerJointHardware',
    },
    'Middle chassis': 'Spine Door Clamps',
    'Battery': 'Crown Hatch CrownBolts PackLimit PackBands',
    'Electronics': {
        'Controller stack': 'Controller AGM01 ControlPosts ControlNuts ControlScrews ControlScrewsWashers',
        'Motor shield': 'PCB Land Tails SMD Drivers Protection Reset Passives Cans Terminals Pins VIN '
                        'BentPins Sockets HeaderSolder Standoffs RearNuts ShieldScrews ShieldScrewsWashers',
        'Bluetooth': 'HC05 RadioBridge KeeperBolts KeeperNuts',
    },
    'Power': {
        'Rocker switch': 'Switch RockerKeeper SwitchHardware',
        'Voltage regulator': 'Regulator BuckBridge BuckTie',
        'Fuse': 'FuseSleeve FuseTies FuseLead',
        'Motor capacitor': 'VMCap CapTie',
    },
    'Wiring': 'Elbows Housings Bends Plugs Wire3 Wire4 Wire5 Wire6',
    'Clearance envelopes': 'MotorExits PlugAllowance BendAllowance U1PlugSpace PCMReserve',
}

LABELS = {
    'Spine': 'Middle frame', 'Door': 'Middle cover', 'Clamps': 'Cover hardware',
    'Crown': 'Battery crown', 'Hatch': 'Battery hatch', 'PackLimit': 'Battery envelope',
    'Controller': 'FRDM-K64F', 'HC05': 'HC-05', 'RadioBridge': 'Bluetooth bridge',
    'BuckBridge': 'Regulator bridge', 'Switch': 'Rocker body',
}


def components(parts):
    result = parts.copy()
    for source, groups in SPLITS.items():
        seq = result.pop(source)
        assert sorted(i for indices in groups.values() for i in indices) == list(range(len(seq)))
        for name, indices in groups.items():
            result[name] = [seq[i] for i in indices]
    return result


def organize(doc):
    import re

    def populate(branch, parent=None):
        if isinstance(branch, str):
            for name in branch.split():
                obj = doc.getObject(name)
                obj.Label = LABELS.get(name, re.sub(r'(?<=[a-z])(?=[A-Z])', ' ', name))
                parent.addObject(obj)
            return
        for label, children in branch.items():
            group = doc.addObject('App::DocumentObjectGroup', label.replace(' ', '') + 'Group')
            group.Label = label
            if parent is not None:
                parent.addObject(group)
            populate(children, group)

    populate(TREE)
