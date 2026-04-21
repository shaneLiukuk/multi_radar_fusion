#! /usr/bin/python3
import ftplib
import sys
import os
import json
import requests
import datetime
from requests_toolbelt import MultipartEncoder

tenant_access_token = ""
download_base_path = "https://calmcar-ai.feishu.cn/file/"

def get_tenant_access_token():
    print("开始获取许可")
    global tenant_access_token
    url = "https://open.feishu.cn/open-apis/auth/v3/tenant_access_token/internal/"
    post_data = {"app_id":"cli_a72eaa58a030900b", "app_secret":"MVYbAosCJJy7CZeTR7w8vbrhLrf60pr3"}
    r = requests.post(url, data=post_data)
    tenant_access_token = r.json()["tenant_access_token"]
    print("成功获取许可")

def upload_file(file_name, folder_path):
    print("开始上传云空间")
    global tenant_access_token
    upload_folder = "S93DfQACVl6m0Sdcvg3cy7BCnPb"
    file_path = folder_path + "/" + file_name
    file_size = os.path.getsize(file_path)
    url = "https://open.feishu.cn/open-apis/drive/v1/files/upload_all"
    form = {'file_name': str(file_name),
            'parent_type': 'explorer',
            'parent_node': upload_folder,
            'size': str(file_size),
            'file': (open(file_path, 'rb'))}
    multi_form = MultipartEncoder(form)
    headers = {"Authorization":"Bearer " + str(tenant_access_token)}
    headers['Content-Type'] = multi_form.content_type
    response = requests.request("POST", url, headers=headers, data=multi_form)
    print(response.json())
    print("成功上传云空间")
    return response.json()["data"]["file_token"]

def update_doc_online(commit_id, last_author, last_message, current_branch):
    global doc_url_table_view
    print("正在上传在线文档")
    app_token = "SK32bhxMLaenCEsIj0acJuMsnPh"
    table_id = "tblIsB7PIs5Dq5Jc"
    view_id = "veweha88FU"
    swc_name = "CtApRadar_Perception"
    date01 = datetime.date.today()
    date_int = date01.year * 10000 + date01.month * 100 + date01.day
    doc_url_table_view = f"https://calmcar-ai.feishu.cn/base/{app_token}?table={table_id}&view={view_id}"
    app_url = f"https://open.feishu.cn/open-apis/bitable/v1/apps/{app_token}/tables/{table_id}/records"
    post_data = {
        'fields': {
            '项目': "上汽J6B_IS4PR",
            'SWC模块': swc_name,
            '发布人': last_author,
            '分支': current_branch,
            '发版日期': date_int,
            'soft location':"http://git.calmcar.com/mifa/demo/radar_perception/-/tree/master",
            'commit hash': commit_id,
            '模块变更记录': last_message
        }
    }
    header = {
        "content-type": "application/json", 
        "Authorization": "Bearer " + str(tenant_access_token)
    }
    r = requests.post(app_url, data=json.dumps(post_data), headers=header)
    print(r.json())
    print("上传在线文档结束")

def send_message(file_name, author_name, commit_message):
    global tenant_access_token 
    global download_file_path
    global doc_url_table_view
    
    # 【内部】Cariad泊车融合算法外派沟通群
    chat_id = "oc_201fbda3935f7393f5c9c842eef2aa85"
    
    # 飞书功能管理/验证
    # chat_id = "oc_34d84452b46c0f58e6a3b21283ffbfe4"
    
    user_info = [
        {"id": "ou_4ec916fdb2904dfc46c2bbcd0ef6d710", "name": "李耀"},
        {"id": "ou_6bee612a336227ec126228e08b90a4de", "name": "张宝胜"},
        {"id": "ou_baacc8293a1c9f86f3268173c14b3bcf", "name": "宋美光"},
        {"id": "ou_9bb8458dbc91469123499d447189a414", "name": "谭瑞"},
        {"id": "ou_1cb0819d4d5d4b2beb2011040c29db07", "name": "亓文越"}
    ]
    
    module_name = "fusion_perception"
    folder_path = "https://calmcar-ai.feishu.cn/drive/folder/S93DfQACVl6m0Sdcvg3cy7BCnPb"
    current_time = datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S")
    
    # version
    version_info = file_name.replace('.tgz', '')
    version_info = version_info.replace('.tar.gz', '')
    version_info = version_info.replace('.zip', '')
    
    # 构建消息内容（完全按照图片样式）
    post_content = {
        "zh_cn": {
            "title": f"{module_name} 模块集成完成啦",
            "content": [
                [{
                    "tag": "hr"
                }],
                # 第二行通知人员
                [
                    {"tag": "emotion", "emoji_type": "SMILE"},
                    {"tag": "text", "text": "通知："},
                    {"tag": "at", "user_id": user_info[0]["id"]},
                    {"tag": "at", "user_id": user_info[1]["id"]},
                    {"tag": "at", "user_id": user_info[2]["id"]},
                    {"tag": "at", "user_id": user_info[3]["id"]},
                    {"tag": "at", "user_id": user_info[4]["id"]}
                ],
                [{
                    "tag": "hr"
                }],
                # 表格标题行
                [
                    {"tag": "text", "text": "项目：", "style": ["bold"]},
                    {"tag": "text", "text": "Cariad"}
                ],
                # 表格数据行
                [
                    {"tag": "text", "text": "版本：", "style": ["bold"]},
                    {"tag": "text", "text": version_info}
                ],
                [
                    {"tag": "text", "text": "发布者：", "style": ["bold"]},
                    {"tag": "text", "text": author_name}
                ],
                [
                    {"tag": "text", "text": "发布时间：", "style": ["bold"]},
                    {"tag": "text", "text": current_time}
                ],
                [{
                    "tag": "hr"
                }],
                # 文件信息单独行（与图片一致）
                [
                    {"tag": "text", "text": "文件：", "style": ["bold"]},
                    {"tag": "text", "text": file_name}
                ],
                [{
                    "tag": "hr"
                }],
                # 修改信息
                [
                    {"tag": "text", "text": "修改信息：", "style": ["bold"]},
                    {"tag": "text", "text": commit_message}
                ],
                [{
                    "tag": "hr"
                }],
                # 操作链接
                [
                    {"tag": "text", "text": "所在目录：", "style": ["bold"]},
                    {"tag": "a", "href": folder_path, "text": "点击查看"}
                ],
                [{
                    "tag": "hr"
                }],
                [
                    {"tag": "text", "text": "下载路径：", "style": ["bold"]},
                    {"tag": "a", "href": download_file_path, "text": "点击下载"}
                ],
                [{
                    "tag": "hr"
                }],
                [
                    {"tag": "text", "text": "详情链接：", "style": ["bold"]},
                    {"tag": "a", "href": doc_url_table_view, "text": "点击查看完整记录"}
                ]
            ]
        }
    }
    
    # 发送消息
    url = "https://open.feishu.cn/open-apis/im/v1/messages"
    params = {"receive_id_type": "chat_id"}
    req = {
        "receive_id": chat_id,
        "msg_type": "post",
        "content": json.dumps(post_content)
    }
    headers = {
        "content-type": "application/json",
        "Authorization": "Bearer " + str(tenant_access_token)
    }
    response = requests.post(url, params=params, headers=headers, data=json.dumps(req))
    print(response.headers.get('X-Tt-Logid', ''))
    print(response.text)

if __name__ == "__main__":
    if len(sys.argv) < 4:
        print("参数错误：请提供 提交人 提交信息 文件夹路径 文件名")
        print(sys.argv)
        sys.exit(1)
    
    # #上传88服务器
    # upload_file_path=sys.argv[4]
    # base_file_name=os.path.basename(upload_file_path)
    # print(base_file_name)
    # ftp_ip="192.168.199.88"
    # ftp=ftplib.FTP(ftp_ip)
    # ftp.login("cc_hardware","elV:6k!G")
    # fp=open(upload_file_path,"rb")
    # bufsize=1024
    # ftp.cwd("/Software/calmcar_j6m/fusion_perception")
    # ftp.storbinary("STOR "+base_file_name,fp)
    # fp.close()
    # ftp.quit()

    commit_id = sys.argv[1]
    last_author = sys.argv[2]
    current_branch = sys.argv[3]
    last_message = sys.argv[4]
    
    
    print(f"COMMIT_ID={commit_id}")
    print(f"LAST_AUTHOR={last_author}")
    print(f"LAST_MESSAGE={last_message}")
    print(f"CURRENT_BRANCH={current_branch}")
    last_message = last_message.replace('-space-', ' ')
    
    get_tenant_access_token()
    update_doc_online(commit_id, last_author, last_message, current_branch)
    
    # for file_name in file_list:
    #     try:
    #         file_token = upload_file(file_name, folder_path)
    #         download_file_path = download_base_path + file_token
    #         commit_message = commit_message.replace('-space-', ' ')
    #         update_doc_online(author_name, commit_message, file_name, download_file_path)
    #         send_message(file_name, author_name, commit_message)
    #     except Exception as e:
    #         print(f"处理文件 {file_name} 时出错：{str(e)}")
    
    print("所有文件处理完成")
    sys.exit(0)