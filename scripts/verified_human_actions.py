"""已验证人形动作目录；只描述已有执行器，不把机构演示计为人形接触。"""

def actions():
    return [
        {'id':'l3_green','title':'绿色按钮：按压切换亮灭','mode':'mobile','executor':'l3_green'},
        {'id':'cabinet_button','title':'动力柜绿色按钮（Btn05）：按压并松开','mode':'cabinet','executor':'cabinet_button'},
        {'id':'cabinet_knob','title':'动力柜旋钮（Knob01）：夹把手中心正反转','mode':'cabinet','executor':'cabinet_knob',
         'note':'自由转轴±30°传动验证，非真实档位负载'},
        *[{'id':f'valve_{i+1}_{direction}', 'title':f'阀门{i+1}：'+('正转90°' if angle>0 else '反转90°'),
           'mode':'bench','executor':'valve','index':i,'angle':angle}
          for i in range(3) for direction,angle in [('positive',90.),('negative',-90.)]],
    ]

def resolve(action_id):
    for row in actions():
        if row['id']==action_id:return dict(row)
    raise ValueError('未知已验证人形动作：'+str(action_id))
