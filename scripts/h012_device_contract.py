"""按用户v2规范生成仿真设备桥名称；是受限子集，不冒充完整robot_runtime契约。"""
import re


class DeviceTopics:
    def __init__(self, robot='rm65_robot', role='sim'):
        self._token(robot)
        if role != 'sim':
            raise ValueError('此资产只作者化sim设备桥')
        self.root = '/'+robot+'/'+role

    @staticmethod
    def _token(value):
        if not re.fullmatch('[a-z][a-z0-9_]*', value):
            raise ValueError('非法接口名称：'+value)

    def path(self, *parts):
        for p in parts:self._token(p)
        return self.root+'/'+'/'.join(parts)

    def arm(self, side, leaf, domain='feedback'):
        if side not in ['left','right']:raise ValueError(side)
        return self.path(side+'_arm',domain,leaf)

    def camera(self, role, leaf):
        return self.path(role,'color',leaf)

    def base(self, leaf):
        return self.path('chassis',leaf)

    def relative(self, full):
        if not full.startswith(self.root+'/'):raise ValueError(full)
        return full[len(self.root)+1:]
