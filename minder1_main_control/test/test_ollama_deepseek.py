import unittest
import requests
import os.path as osp

from mpl_tools import common


class MyTestCase(unittest.TestCase):
    def test_something(self):
        API_URL = "http://localhost:11434/api/generate"

        prompt = "假设你是粥铺机器人，顾客对你说：我想喝碗粥，你知道现在还没有煮好粥，那么你应该给他做的动作：1. 煮粥，2. 盛粥。请直接回答问题，不要输出思考过程，以序号回答。"

        # 定义请求的payload
        payload = {
            "model": "deepseek-r1:7b",  # 替换为你的模型名称
            "prompt": prompt,
            "stream": False,  # 是否使用流式响应，False表示一次性返回完整响应
            "max_tokens": 1,
        }

        # 发送POST请求到Ollama API
        response = requests.post(API_URL, json=payload)

        # 检查响应状态码
        if response.status_code == 200:
            # 解析响应内容
            response_data = response.json()

            # 提取生成的文本
            generated_text = response_data.get("response", "")

            # 打印生成的文本
            print("生成的文本：", generated_text)
        else:
            print(f"请求失败，状态码：{response.status_code}")
            print("响应内容：", response.text)

    def test_func(self):
        print(common.extract_number_and_text("abc123."))  # 输出: (123,), ('abc',)
        print(common.extract_number_and_text("abc123def"))  # 输出: (), ('abc123def',)
        print(common.extract_number_and_text("abc"))  # 输出: (), ('abc',)
        print(common.extract_number_and_text("abc456def789"))  # 输出: (), ('abc456def789',)
        print(common.extract_number_and_text("abc456def789xyz"))  # 输出: (), ('abc456def789xyz',)
        print(common.extract_number_and_text("abc456def789xyz1011!"))  # 输出: (1011,), ('abc456def789xyz',)

    def test_gpu_usage(self):
        gpu_info = common.get_gpu_info()
        print("\n-----------------------")
        if gpu_info:
            for i, info in enumerate(gpu_info):
                print(f"GPU {i}:")
                print(f"  Total Memory: {info['total_memory']} MiB")
                print(f"  Free Memory: {info['free_memory']} MiB")
                print(f"  Used Memory: {info['used_memory']} MiB")

    def test_replace(self):
        text = "The first value is @{1}, the second is @{2}, and the third is @{3}."
        values = [10, 20, 30]
        print(common.replace_placeholders_with_braces(text, values))

        values = [10, 20, 30, 40]
        print(common.replace_placeholders_with_braces(text, values))

    def test_chinese_num(self):
        text = "已经煮了8分钟了，预计还需要52分钟就能煮好"
        print(common.convert_numbers_to_words(text))

    def test_generate_voice(self):
        from minder1_main_control.llm_interface import LLMTextToSpeech, PlayManager
        from rclpy.node import get_logger

        config = common.load_yaml(osp.expanduser("~/openmind/minder1_ros/minder1_main_control/config/llm.yaml"))
        play_manager = PlayManager()

        tts = LLMTextToSpeech(config, play_manager, get_logger("abc"))
        tts.generate_speech_with_text(
            "指示已收到，请给我一些时间思考。", 0
        )

    def test_ab(self):
        import re

        s = ("客人想要听笑话，这不属于上述任何特定情景，因此我会礼貌地回答："
             "当然可以，这里有一个简单的笑话：有一天，一只猫和一只狗在争论谁更聪明。猫说：“我可以在树上玩耍。”狗想了想，说：“那你能把门打开让主人进来吗？”希望这个小笑话能让你开心一笑！")

        def try_split_with_think(generated_text):
            if generated_text is None:
                return None, None

            split_list = generated_text.split("</think>")
            print(split_list)
            if len(split_list) == 1:
                answer = re.sub("\s+", " ", generated_text)
                if "\n" in answer:
                    # self._logger.warning("🟡 Paragraph detected, return only the last sentence")
                    answer = answer.strip().split("\n")[-1].strip()
                return answer, None

            if len(split_list) >= 2:
                # if len(split_list) > 2:
                    # self._logger.warning("More than 2 segments is not supported, using the first two")
                answer = re.sub("\s+", " ", split_list[1])

                last_thought = split_list[0].strip().split("\n")[-1].strip()
                # self._logger.info(f"Last thought was: {last_thought}")
                return answer, last_thought

            a, l = try_split_with_think(s)
            print(a, l)


if __name__ == "__main__":
    unittest.main()
