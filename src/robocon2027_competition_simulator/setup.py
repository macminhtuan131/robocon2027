from setuptools import setup
from pathlib import Path

name = 'robocon2027_competition_simulator'
data = [('share/ament_index/resource_index/packages', ['resource/' + name]),
        ('share/' + name, ['package.xml'])]
for folder in ['launch', 'control', 'config', 'robot_maps', 'models', 'worlds', 'urdf', 'rviz']:
    for p in Path(folder).rglob('*'):
        if p.is_file() and '__pycache__' not in p.parts and p.suffix not in ('.pyc', '.pyo'):
            data.append((str(Path('share') / name / p.parent), [str(p)]))
setup(
    name=name, version='0.1.0', packages=[name, 'control'], data_files=data,
    install_requires=['setuptools'], zip_safe=True,
    maintainer='Simulation Team', maintainer_email='team@example.com',
    description='Two robot competition simulation', license='Apache-2.0',
    entry_points={'console_scripts': [
        'competition_manager = robocon2027_competition_simulator.competition_manager:main',
        'robot1_pick_place = robocon2027_competition_simulator.robot1_pick_place:main',
        'odom_tf_splitter = robocon2027_competition_simulator.odom_tf_splitter:main',
        'tf_aggregator = robocon2027_competition_simulator.tf_aggregator:main',
        'transfer_robot = robocon2027_competition_simulator.transfer_demo:main',
        'transfer_referee = robocon2027_competition_simulator.transfer_referee:main',
        'tower_builder = robocon2027_competition_simulator.tower_demo:main',
        'mustika_transporter = robocon2027_competition_simulator.mustika_demo:transporter_main',
        'mustika_builder = robocon2027_competition_simulator.mustika_demo:builder_main',
        'mustika_referee = robocon2027_competition_simulator.mustika_referee:main',
        'match_referee = robocon2027_competition_simulator.match_referee:main',
        'match_strategy = robocon2027_competition_simulator.match_strategy:main',
        '1keyboard_control = control.1keyboard_control:main',
        '2keyboard_control = control.2keyboard_control:main',
        ]})
