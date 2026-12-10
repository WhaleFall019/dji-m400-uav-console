"""A closed skill catalog: the model chooses a skill; handlers own execution."""
from math import isfinite

NUMBER={'type':'number'}
SKILLS={
 'person_detect':{'title':'人员识别','description':'开启或关闭相机人员识别，回传检测框和稳定人员编号；不移动飞机。',
                  'fields':{'enabled':{'type':'boolean'}}},
 'person_follow':{'title':'人员跟踪','description':'通过语音指定要跟踪的人员。target_id 只填写原话明确给出的编号；未说编号时只允许画面中唯一有效的人员，多人时要求语音指定编号。',
                  'fields':{'target_id':{'type':'integer'},'speed_mps':NUMBER,'height_fraction':NUMBER}},
 'directional_recon':{'title':'定向侦察','description':'朝指定罗盘方位搜索人员，锁定稳定目标后跟踪；不自动起飞或降落。北0、东北45、东90、东南135、南180、西南225、西270、西北315度。',
                      'fields':{'heading_deg':NUMBER,'speed_mps':NUMBER,'height_fraction':NUMBER}},
 'visual_stop':{'title':'停止视觉任务','description':'结束人员识别、跟踪或侦察任务，关闭识别并清除画面人员编号，交接控制权；不降落。','fields':{}},
}

def call_nodes():
 return [{'type':'object','properties':{'skill':{'type':'string','enum':[name]},
    'args':{'type':'object','properties':spec['fields'],'additionalProperties':False}},
    'required':['skill','args'],'additionalProperties':False} for name,spec in SKILLS.items()]

def valid_call(step):
 if (not isinstance(step,dict) or step.keys()!={'skill','args'}
     or not isinstance(step.get('skill'),str) or step['skill'] not in SKILLS):return False
 args=step['args'];fields=SKILLS[step['skill']]['fields']
 if not isinstance(args,dict) or not args.keys()<=fields.keys():return False
 for key,value in args.items():
  kind=fields[key]['type']
  if kind=='boolean':
   if type(value) is not bool:return False
  elif kind=='integer':
   if type(value) is not int or not 1<=value<=2**53-1:return False
  elif type(value) not in (int,float) or not -1.7976931348623157e308<=value<=1.7976931348623157e308 or not isfinite(value):return False
  elif key=='heading_deg' and not 0<=value<360:return False
  elif key=='speed_mps' and not .2<=value<=2:return False
  elif key=='height_fraction' and not .15<=value<=.65:return False
 return True

def planner_prompt():
 rows=['人员识别、跟踪、侦察和停止视觉任务使用技能节点 {"skill":"名称","args":{参数}}。技能节点放在 steps 中。仅填写原话明确给出的参数，不猜编号、方位、速度或画面比例。']
 rows += [name+'：'+spec['description']+' 可用参数：'+','.join(spec['fields']) for name,spec in SKILLS.items()]
 rows += ['原话：开启人员识别\n计划：{"steps":[{"skill":"person_detect","args":{"enabled":true}}]}',
          '原话：关闭人员识别\n计划：{"steps":[{"skill":"person_detect","args":{"enabled":false}}]}',
          '原话：跟踪目标编号3\n计划：{"steps":[{"skill":"person_follow","args":{"target_id":3}}]}',
          '原话：向北侦察人员\n计划：{"steps":[{"skill":"directional_recon","args":{"heading_deg":0}}]}',
          '原话：停止跟踪\n计划：{"steps":[{"skill":"visual_stop","args":{}}]}']
 return '\n'.join(rows)
