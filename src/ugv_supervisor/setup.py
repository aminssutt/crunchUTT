from setuptools import setup
import os
from glob import glob

package_name = 'ugv_supervisor'

# Scripts shippés dans share/<pkg>/scripts (run_mission.sh notamment). Doivent
# être en chemins RELATIFS pour colcon. On regarde uniquement le dossier
# 'scripts/' à côté de setup.py (cf. _ensure_scripts_dir ci-dessous).
_scripts_in_pkg = sorted(glob('scripts/*.sh'))


setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'scripts'), _scripts_in_pkg),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='CRUNCH UTT Innovation',
    maintainer_email='contact@example.com',
    description='Supervision et envoi de but pour le UGV autonome hors-route.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'dashboard          = ugv_supervisor.dashboard:main',
            'goal_sender        = ugv_supervisor.goal_sender:main',
            'web_launcher       = ugv_supervisor.web_launcher:main',
            'velocity_modulator = ugv_supervisor.velocity_modulator:main',
        ],
    },
)
