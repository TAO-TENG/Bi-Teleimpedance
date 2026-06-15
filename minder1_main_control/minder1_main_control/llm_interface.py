#!/usr/bin/env python3
import glob
import os
import os.path as osp
import random
import wave
import numpy as np
import threading
import queue
import datetime
import pyaudio
import librosa
import audioop
import sounddevice  # noqa: F401

import requests
import rclpy
import time
import pydub
import re
import collections

import whisper
import ChatTTS
import torch
import torchaudio

from transformers import M2M100ForConditionalGeneration

import simpleaudio as sa
from pydub import AudioSegment

from minder1_main_control.tokenization_small100 import SMALL100Tokenizer

from mpl_tools import common


class PlayManager:
    def __init__(self):
        self.current_player = None

    def play(self, audio_segment, non_stop_option=False):
        if not non_stop_option:
            self.stop()

        raw_data = audio_segment.raw_data
        sample_width = audio_segment.sample_width
        frame_rate = audio_segment.frame_rate
        channels = audio_segment.channels

        wave_obj = sa.WaveObject(raw_data, channels, sample_width, frame_rate)
        self.current_player = wave_obj.play()

    def stop(self):
        if self.current_player and self.current_player.is_playing():
            self.current_player.stop()
            self.current_player = None


class Microphone:
    def __init__(self, device_key):
        self._device_index = -1
        self._channels = -1
        self._sampling_rate = -1

        self._microphone = None
        self._pyaudio_stream = None

        self.select_microphone(device_key)

    def select_microphone(self, device_key):
        audio_handle = pyaudio.PyAudio()

        for idx in range(audio_handle.get_device_count()):
            dev = audio_handle.get_device_info_by_index(idx)
            print(f"{idx}: {dev['name']}, Input Chn: {dev['maxInputChannels']}, SR: {dev['defaultSampleRate']}")
            if device_key in dev["name"]:
                self._device_index = idx
                self._channels = int(dev["maxInputChannels"])
                self._sampling_rate = int(dev["defaultSampleRate"])

        audio_handle.terminate()

        if self._device_index == -1:
            raise RuntimeError(f"Cannot find microphone with key {device_key}")

        supported_rates = self.test_supported_sample_rates(self._device_index)
        if not supported_rates:
            raise RuntimeError(f"The device '{device_key}' is not supported")

        self._sampling_rate = supported_rates[-1]

        self._microphone = pyaudio.PyAudio()
        self._pyaudio_stream = self._microphone.open(
            format=pyaudio.paInt16,
            channels=self._channels,
            rate=self._sampling_rate,
            input=True,
            input_device_index=self._device_index,
            frames_per_buffer=1024,
        )

    @property
    def channels(self):
        return self._channels

    @property
    def rate(self):
        return self._sampling_rate

    def read(self):
        return self._pyaudio_stream.read(1024, exception_on_overflow=False)

    def get_sample_size(self):
        return self._microphone.get_sample_size(pyaudio.paInt16)

    @staticmethod
    def test_supported_sample_rates(device_index):
        p = pyaudio.PyAudio()
        device_info = p.get_device_info_by_index(device_index)
        common.print_info(f"Testing device: {device_info['name']}")

        supported_rates = []
        for sr in [8000, 11025, 16000, 22050, 32000, 44100, 48000, 96000]:
            try:
                stream = p.open(
                    format=pyaudio.paInt16,
                    channels=device_info["maxInputChannels"],
                    rate=sr,
                    input=True,
                    input_device_index=device_index,
                    frames_per_buffer=1024,
                )
                supported_rates.append(sr)
                stream.close()
            except OSError:
                pass

        common.print_info(f"Supported sample rates: {supported_rates}")
        p.terminate()
        return supported_rates


class TailingRemover:
    def __init__(self, audio_path, hop_length=960, threshold=0.8):
        assert osp.isfile(audio_path), common.print_error(f"Path {audio_path} is not a file")

        self._raw_audio = AudioSegment.from_wav(audio_path)

        self._output_path = common.get_file_path_with_name_suffix(audio_path, "_t")

        y, sr = librosa.load(audio_path, sr=None)
        self._y = y
        self._sr = sr

        self._hop_length = hop_length
        self._threshold = threshold

    def get_last_non_silent_time(self, top_db=30):
        non_silent_intervals = librosa.effects.split(self._y, top_db=top_db, hop_length=self._hop_length)

        total_time_ms = librosa.get_duration(y=self._y, sr=self._sr) * 1000
        if len(non_silent_intervals) == 0:
            common.print_warning("Audio has no sound")
            return 0.0, 0.0

        last_interval = non_silent_intervals[-1]

        start_time_ms = librosa.frames_to_time(last_interval[0], sr=self._sr, hop_length=self._hop_length)

        common.print_info(f"Found last non silent interval: {start_time_ms} | {total_time_ms}")
        return start_time_ms, total_time_ms

    def trim_independent_syllable(self):
        start_time, total_time = self.get_last_non_silent_time()

        if start_time > 0 and float(start_time) / total_time >= self._threshold:
            trimmed_audio = self._raw_audio[:start_time]

            trimmed_audio.export(self._output_path, format="wav")
            common.print_warning("Last syllable removed")
        else:
            self._raw_audio.export(self._output_path, format="wav")
            common.print_info("No last syllable to remove")


class LLMInterface:
    def __init__(self, yaml_config, logger):
        self.config = yaml_config
        self._logger = logger

        self.microphone = Microphone(self.config["device_key"])

        self.llm_answer_generator = LLMAnswerGenerator(self.config, logger)

        self.voice_recognizer = VoiceRecognizer(self.config)

        cache_dir = osp.expanduser("~/openmind_ws/model")
        self._translator_model = M2M100ForConditionalGeneration.from_pretrained(
            self.config["translation_model"],  # "alirezamsh/small100",
            low_cpu_mem_usage=True,
            cache_dir=cache_dir,
            local_files_only=True,
        )
        self._tokenizer = SMALL100Tokenizer.from_pretrained(self.config["translation_model"])

        self.recognized_data_queue = queue.Queue(maxsize=1)
        self._successive_dialog_deque = collections.deque(maxlen=self.config["maximum_concerned_input"])
        self.latest_id = ""

        self.audio_recognition_thread = threading.Thread(target=self.audio_input_recognition)
        self.audio_recognition_thread_stop_flag = False
        self.audio_recognition_thread.start()

        self.stop_event = threading.Event()
        self.start_event = threading.Event()

    def select_microphone(self, searching_key):
        target_input_device_id = self.find_available_device(searching_key)

        if target_input_device_id < 0:
            raise KeyError(f"unable to find input device: {searching_key}")
        else:
            common.print_info(f"Selected audio input device id: {target_input_device_id}")

        return target_input_device_id

    @staticmethod
    def find_available_device(device_key):
        audio_handle = pyaudio.PyAudio()

        target_idx = -1
        for idx in range(audio_handle.get_device_count()):
            dev = audio_handle.get_device_info_by_index(idx)
            print(f"{idx}: {dev['name']}, Input Chn: {dev['maxInputChannels']}, Default SR: {dev['defaultSampleRate']}")
            if device_key in dev["name"]:
                target_idx = idx

        audio_handle.terminate()
        return target_idx

    @staticmethod
    def resample_audio(input_data, old_rate, new_rate):
        state = None
        new_fragment, state = audioop.ratecv(
            input_data,
            2,  # Sample width (2 bytes for int16)
            1,  # Number of channels (mono)
            old_rate,  # Input sample rate
            new_rate,  # Output sample rate
            state,  # State for conversion
        )
        resampled_data = np.frombuffer(new_fragment, dtype=np.int16)
        return resampled_data

    def record_audio(self, wave_out_path):
        wf = wave.open(wave_out_path, "wb")
        wf.setnchannels(self.microphone.channels)
        wf.setsampwidth(self.microphone.get_sample_size())
        wf.setframerate(self.microphone.rate)

        no_sound_time = float("inf")
        no_sound_time_set = False

        start_time = time.time()
        while rclpy.ok():
            if time.time() - start_time > self.config["record_timeout"]:
                break

            data = self.microphone.read()

            samples = np.frombuffer(data, dtype=np.int16)
            amplitude = np.abs(samples).mean()

            if amplitude <= self.config["amplitude_threshold"] and not no_sound_time_set:
                no_sound_time = time.time()
                no_sound_time_set = True

            if time.time() - no_sound_time > self.config["no_sound_timeout"]:
                self._logger.info("🔇 Record stopped due to no sound")
                break

            wf.writeframes(data)

        wf.close()

    def llm_content_generation(self, mission_context):
        try:
            new_input = self.recognized_data_queue.get(timeout=0.1)
        except queue.Empty:
            return None

        recognized_text = new_input[0]
        lang_code = new_input[1]
        current_id = new_input[2]

        # TODO consider timestamp
        self._successive_dialog_deque.append(new_input)

        if lang_code != "zh":
            # FIXME return not used
            self.language_translation(recognized_text, lang_code, "zh")

        is_shortcut_matched, checked_msg = self.llm_answer_generator.check_if_shortcut_matched(
            recognized_text, lang_code, mission_context
        )

        if is_shortcut_matched:
            return checked_msg

        if checked_msg is not None:
            if current_id != self.latest_id:
                return None

            generated_text = self.llm_answer_generator.generate_answer(checked_msg, lang_code, mission_context)
            if current_id != self.latest_id:
                return None

            mission_cmd = self.llm_answer_generator.process_answer(generated_text, lang_code, mission_context)

            if current_id != self.latest_id:
                return None

            return mission_cmd

        return None

    def audio_input_recognition(self):
        while not self.audio_recognition_thread_stop_flag:
            data = self.microphone.read()

            samples = np.frombuffer(data, dtype=np.int16)
            amplitude = np.abs(samples).mean()

            if amplitude <= self.config["amplitude_threshold"]:
                time.sleep(0.1)
                continue

            self._logger.info(f"🎚 Amplitude {amplitude} exceed threshold {self.config['amplitude_threshold']}")

            self.llm_answer_generator.play_manager.stop()

            # set new id to override our id in execution
            input_id = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
            self.latest_id = input_id

            audio_path = "/tmp/recorded_audio.wav"
            self.record_audio(audio_path)

            recognized_text, lang_code = self.voice_recognizer.voice_to_text(audio_path)
            self._logger.info(f"📡 Recognized text: '{recognized_text}' | lang: {lang_code}")

            # Remove easy to confuse words
            if recognized_text.lower() in self.config["recognized_text_for_filtering"]:
                continue

            self.recognized_data_queue.put([recognized_text, lang_code, input_id])

            time.sleep(0.1)

    @common.timeit
    def language_translation(self, input_text, input_language, target_language):
        self._tokenizer.src_lang = input_language
        self._tokenizer.tgt_lang = target_language
        encoded_zh = self._tokenizer(input_text, return_tensors="pt")
        generated_tokens = self._translator_model.generate(**encoded_zh)
        result = self._tokenizer.batch_decode(generated_tokens, skip_special_tokens=True)

        return result


class VoiceRecognizer:
    def __init__(self, yaml_config):
        self.config = yaml_config

        device = "cuda"  # or "cpu" for CPU
        model_file = os.path.expanduser(self.config["voice_recognition_model"])
        self.model = whisper.load_model(model_file, device=device)

    @common.timeit
    def voice_to_text(self, audio_file):
        detection = self.model.transcribe(audio=audio_file)

        return detection["text"], detection["language"]


class LLMAnswerGenerator:
    def __init__(self, yaml_config, logger):
        self.config = yaml_config
        self._logger = logger

        self._e_stop = False

        self._llm = self.config["responding_model"]
        self._api_url = self.config["api_url"]

        if not common.check_ollama_service_availability(self._api_url, self._llm):
            raise SystemError("LLM model server offline")

        self.play_manager = PlayManager()
        self.tts_generator = LLMTextToSpeech(self.config, self.play_manager, logger)

    def e_stop(self):
        self.play_manager.stop()
        self._e_stop = True

    def play_predefined_audio(self, mission_cmd, language):
        if language == "zh":
            audio_dir = osp.expanduser(self.config["predefined_audio_dir_zh"])
        else:
            audio_dir = osp.expanduser(self.config["predefined_audio_dir_en"])

        try:
            mission_audio = glob.glob(osp.join(audio_dir, self.config["predefined_audio"][mission_cmd] + "*.wav"))
        except KeyError:
            self._logger.warning(f"⭕ Mission '{mission_cmd}' have no corresponding audio")
            return

        if not mission_audio:
            self._logger.warning(f"🟡 No predefined audio found for {mission_cmd}")
            return

        random_audio = random.choice(mission_audio)
        self._logger.info(f"🎲 Selected random audio '{random_audio}'")
        sound = AudioSegment.from_wav(random_audio)
        self.play_manager.play(sound)

    def check_if_negation(self, message, language, shortcut):
        for w in self.config["negative_words"]:
            if w in message:
                prompt = self.create_negative_check_prompt(message, shortcut)
                generated_text = self.send_to_ollama(prompt, language, self.config["query_timeout"])
                answer, _ = self.try_split_with_think(generated_text)
                if answer is not None and "0" in answer:
                    return True
        return False

    def check_if_inquiring(self, message, language, shortcut):
        for w in self.config["inquiring_words"]:
            if w in message:
                prompt = self.create_inquiring_check_prompt(message, shortcut)
                generated_text = self.send_to_ollama(prompt, language, self.config["query_timeout"])
                answer, _ = self.try_split_with_think(generated_text)
                if answer is not None and "0" in answer:
                    return True
        return False

    def try_alter_mission_cmd_with_context(self, mission_cmd, language, mission_context):
        if mission_context.current_mission != "":
            self.play_predefined_audio("unable_to_proceed", language)
            return None

        altered_mission = mission_context.try_alter_mission(mission_cmd)
        audio_thread = threading.Thread(target=self.play_predefined_audio, args=(altered_mission, language))
        audio_thread.start()
        return altered_mission

    def _check_shortcut_match_message(self, message):
        for canonical_shortcut, shortcut_dict in self.config["cmd_shortcuts"].items():
            variations = list(shortcut_dict["variations"])
            variations.append(canonical_shortcut)
            for c in variations:
                if c in message:
                    canonical_msg = message.replace(c, canonical_shortcut)
                    return True, canonical_shortcut, shortcut_dict["cmd"], canonical_msg
        return False, None, None, None

    def check_if_shortcut_matched(self, message, lang_code, mission_context):
        is_matched, shortcut_str, cmd, canonical_msg = self._check_shortcut_match_message(message)
        if is_matched:
            self._logger.info(f"🏸 Cmd shortcut {shortcut_str} matched recognized text {message}")

            if cmd == "good_bye":
                self.e_stop()
                return False, None

            if self.check_if_negation(canonical_msg, lang_code, shortcut_str):
                self._logger.warning(f"🟡 Message {message} does not pass negative check")
                self.play_predefined_audio("good_bye", lang_code)
                return False, None

            if self.check_if_inquiring(canonical_msg, lang_code, shortcut_str):
                self._logger.warning(f"🟡 Message {message} does not pass inquiring check")
                return False, canonical_msg

            mission_cmd = self.try_alter_mission_cmd_with_context(cmd, lang_code, mission_context)
            return True, mission_cmd
        else:
            return False, message

    def generate_answer(self, message, language, mission_context):
        prompt = self.create_prompt(message, language, mission_context)

        if self._e_stop:
            self._e_stop = False
            return None

        generated_text = self.send_to_ollama(prompt, language, self.config["query_timeout"])
        if generated_text is None:
            return None

        return generated_text

    @common.timeit
    def send_to_ollama(self, prompt, language, timeout=5):
        payload = {"model": self._llm, "prompt": prompt, "stream": False, "temperature": 0.1}

        try:
            response = requests.post(self._api_url, json=payload, timeout=timeout)

            if response.status_code == 200:
                response_data = response.json()
                generated_text = response_data.get("response", "")
                self._logger.info(f"🗨 generated_text:\n{generated_text}")
                return generated_text
            else:
                self._logger.error(f"⛔ Request failed，status_code：{response.status_code}")
                return None

        except requests.Timeout:
            self._logger.warning(f"🟠 Query Ollama timeout ({timeout}s)")
            self.play_predefined_audio("not_clear", language)
            return None
        except requests.RequestException as e:
            self._logger.error(f"⛔ Error when querying Ollama: {e}")
            return None

    def try_split_with_think(self, generated_text):
        if generated_text is None:
            return None, None

        split_list = generated_text.split("</think>")
        if len(split_list) == 1:
            if "\n" in generated_text:
                self._logger.warning("🟡 Paragraph detected, return only the last sentence")
                generated_text = generated_text.strip().split("\n")[-1].strip()

            answer = re.sub("\s+", " ", generated_text)
            return answer, None

        if len(split_list) >= 2:
            if len(split_list) > 2:
                self._logger.warning("🟡 More than 2 segments is not supported, using the first two")
            answer = re.sub("\s+", " ", split_list[1])

            last_thought = split_list[0].strip().split("\n")[-1].strip()
            self._logger.info(f"Last thought was: {last_thought}")
            return answer, last_thought

    def process_answer(self, generated_text, lang_code, mission_context):
        answer, last_thought = self.try_split_with_think(generated_text)
        if answer is None:
            return None

        numbers, text = common.extract_number_and_text(answer)
        self._logger.info(f"Mission cmd code: {numbers} | Text {text}")

        mission_cmd = None
        mission_dict = self.config["missions"]
        if len(numbers) == 1 and numbers[0] in mission_dict:
            mission_cmd = mission_dict.get(numbers[0])

        if mission_cmd is not None:
            for k in self.config["missions"]:
                if last_thought is not None and str(k) in last_thought and k != numbers[0]:
                    self._logger.error(f"Division detected: id in last thought: {k} | {numbers[0]}")

            return self.try_alter_mission_cmd_with_context(mission_cmd, lang_code, mission_context)

        error_dict = self.config["errors"]
        if len(numbers) == 1 and numbers[0] in error_dict:
            self.play_predefined_audio(error_dict.get(numbers[0]), lang_code)
            return None

        if len(text) == 1 and len(text[0]) > 0:
            if (lang_code == "zh" and len(text[0]) <= self.config["max_text_length_zh"]) or (
                lang_code == "en" and len(text[0]) <= self.config["max_text_length_en"]
            ):
                if self._e_stop:
                    self._e_stop = False
                    return None

                if len(text[0]) > self.config["text_length_for_thinking"]:
                    play_still_thinking_thread = threading.Thread(
                        target=self.play_predefined_audio, args=("still_thinking", lang_code)
                    )
                    play_still_thinking_thread.start()

                # split the text into list of sub_text
                text_list = self.split_text_into_subtext(text[0], lang_code)

                try:
                    self.tts_generator.remove_generated_wav()
                except FileNotFoundError:
                    pass

                # self.tts_generator.generate_speech_with_text(text[0])
                for index, sub_text in enumerate(text_list):
                    sub_text_infer_thread = threading.Thread(
                        target=self.tts_generator.generate_speech_with_text,
                        args=(
                            sub_text,
                            index,
                        ),
                    )
                    sub_text_infer_thread.start()

                if self._e_stop:
                    self._e_stop = False
                    return None

                # self.tts_generator.play_generated_wav()
                for idx in range(len(text_list)):
                    file_name = f"{self.tts_generator.generate_audio_path_no_suffix}_{idx}_t.wav"
                    # file_name = f"basic_output_{idx}.wav"
                    while not os.path.isfile(file_name):

                        if self._e_stop:
                            self._e_stop = False
                            return None

                        time.sleep(0.01)

                    self.tts_generator.play_specific_generated_wav(file_name)

            else:
                self._logger.warning(f"Text length {len(text[0])} exceed limit")
                self.play_predefined_audio("not_clear", lang_code)

        return mission_cmd

    def split_text_into_subtext_simple(self, text, lang_code):
        if lang_code == "zh":
            text_list = text[0].split("。")
        else:
            text_list = text[0].split(".")
        self._logger.info(f"text_list = {text_list}")
        return text_list

    def split_text_into_subtext(self, text, lang_code):
        print(f"received text for splitting: {text}")

        replacements = {'"': "", "-": "", "'": "", "”": ""}
        for old, new in replacements.items():
            text = text.replace(old, new)

        # Set the delimiter based on the language code
        if lang_code == "zh":
            delimiter = r'([。！？])'
            subtext_min_length = self.config["subtext_min_length_zh"]
        else:
            delimiter = r'([.!?])'
            subtext_min_length = self.config["subtext_min_length_en"]

        # Split the text while keeping the delimiters
        subtexts = re.split(delimiter, text)
        subtexts_with_delimiter = []
        for i in range(0, len(subtexts) - 1, 2):
            part = subtexts[i].strip()  # Get the text part
            delimiter = subtexts[i + 1] if i + 1 < len(subtexts) else ''
            if part:  # Only add non-empty parts
                subtexts_with_delimiter.append(part + delimiter)
        # Check if there is a last part without a delimiter
        if len(subtexts) % 2 == 1:  # If there's an odd number of splits
            last_part = subtexts[-1].strip()
            if last_part:  # Add the last part if it's non-empty
                subtexts_with_delimiter.append(last_part)

        self._logger.info(f"subtexts_with_delimiter = {subtexts_with_delimiter}")

        if len(subtexts) == 1:
            return subtexts

        # Initialize a list to hold the final results
        result_text_list = []
        result_length_list = []

        for current_index, current_text in enumerate(subtexts_with_delimiter):
            # print(f"handling text = {text}")

            if current_index == 0:
                result_text_list.append(current_text)
                result_length_list.append(len(current_text))

            else:
                if result_length_list[-1] < subtext_min_length:
                    result_text_list[-1] = "{0}{1}".format(result_text_list[-1], current_text)
                    result_length_list[-1] = result_length_list[-1] + len(current_text)
                else:
                    result_text_list.append(current_text)
                    result_length_list.append(len(current_text))

            # print(f"result_text_list = {result_text_list}")
            # print(f"result_length_list = {result_length_list}")

        self._logger.info(f"result_text_list = {result_text_list}")
        return result_text_list

    def create_prompt(self, message, language, mission_context):
        # ready_to_serve
        if mission_context.get_congee_cooked_time_in_minutes() >= 60:
            cooking_status_prompt = self.config["cooking_status"][2]
            question_suffix = self.config["question_suffix"][2]
        # cooking_in_process
        elif 0 < mission_context.get_congee_cooked_time_in_minutes() < 60:
            cooking_status_prompt = self.config["cooking_status"][1]
            question_suffix = self.config["question_suffix"][1]
        # not_yet_started
        else:
            cooking_status_prompt = self.config["cooking_status"][0]
            question_suffix = self.config["question_suffix"][0]

        background = common.replace_placeholders_with_braces(
            self.config["background"],
            [
                mission_context.get_congee_cooked_time_in_minutes(),
                mission_context.get_served_times(),
                cooking_status_prompt,
                language,
            ],
        )

        content_limitation = common.replace_placeholders_with_braces(
            self.config["content_limitation"],
            [
                self.config["max_text_length_zh"],
                self.config["max_text_length_en"],
            ],
        )

        return "{0} {1} {2} {3}".format(
            background,
            "".join((self.config["question_prefix"], message, question_suffix)),
            content_limitation,
            self.config["response_format"],
        )

    def create_negative_check_prompt(self, message, shortcut):
        prompt = common.replace_placeholders_with_braces(self.config["negative_check_prompt"], [message, shortcut])
        return prompt

    def create_inquiring_check_prompt(self, message, shortcut):
        prompt = common.replace_placeholders_with_braces(self.config["inquiring_check_prompt"], [message, shortcut])
        return prompt


class LLMTextToSpeech:
    def __init__(self, yaml_config, play_manager, logger):
        self.config = yaml_config
        self._play_manager = play_manager
        self._logger = logger

        self.generate_audio_path_no_suffix = "/tmp/generated_audio"

        self.chat = ChatTTS.Chat()
        asset_dir_path = osp.expanduser(self.config["asset_dir"])
        self.chat.load(
            compile=self.config["compile_enabled"], custom_path=asset_dir_path
        )  # Set to True for better performance

        speaker_pt_file_path = osp.expanduser(self.config["speaker_pt_file"])
        self.speaker = torch.load(speaker_pt_file_path, weights_only=True)

        self.infer_code_params_enabled = self.config["infer_code_params_enabled"]
        self.refine_text_params_enabled = self.config["refine_text_params_enabled"]

        self.refine_text_param = self.config["refine_text_param"]

        self.params_infer_code = ChatTTS.Chat.InferCodeParams(
            spk_emb=self.speaker,  # add sampled speaker
            prompt=self.config["infer_speech_speed"],
            temperature=self.config["infer_temperature"],  # using custom temperature # 0.1
        )
        self.params_refine_text = ChatTTS.Chat.RefineTextParams(
            prompt=self.refine_text_param, top_K=self.config["infer_top_K"], top_P=self.config["infer_top_P"]
        )

        self.params_infer_code_default = ChatTTS.Chat.InferCodeParams(
            spk_emb=self.speaker,  # add sampled speaker only
        )
        self.params_refine_text_default = ChatTTS.Chat.RefineTextParams()

    def remove_generated_wav(self):
        wav_list = sorted(glob.glob(self.generate_audio_path_no_suffix + "*.wav"))
        for audio_path in wav_list:
            os.remove(audio_path)

    @common.timeit
    def generate_speech_with_text(self, text, index):
        formatted_text = self.format_text_for_audio_generation(text)
        self._logger.info(f"formatted_text = {formatted_text}")

        output_wav = self.chat.infer(
            formatted_text,
            params_refine_text=self.params_refine_text
            if self.refine_text_params_enabled
            else self.params_refine_text_default,
            params_infer_code=self.params_infer_code
            if self.infer_code_params_enabled
            else self.params_infer_code_default,
        )

        audio_path = f"{self.generate_audio_path_no_suffix}_{index}.wav"
        for i in range(len(output_wav)):
            try:
                torchaudio.save(audio_path, torch.from_numpy(output_wav[i]).unsqueeze(0), 24000)
            except:
                torchaudio.save(audio_path, torch.from_numpy(output_wav[i]), 24000)

        tr = TailingRemover(audio_path)
        tr.trim_independent_syllable()
        self._logger.info(f"Infer completed for {audio_path}")

    def format_text_for_audio_generation(self, text):
        text = common.convert_numbers_to_words(text)
        replacements = self.config["speech_annotation"]

        for old, new in replacements.items():
            text = text.replace(old, new)

        if text.endswith("[uv_break]"):
            text = text[: -len("[uv_break]")]

        text = f"{text}[uv_break][uv_break]"

        return text

    @staticmethod
    def output_wav_to_mp3(output_file_name):
        wav_output_file_name = f"{output_file_name}.wav"
        mp3_output_file_name = f"{output_file_name}.mp3"

        sound = pydub.AudioSegment.from_wav(wav_output_file_name)
        sound.export(mp3_output_file_name, format="mp3")

    def play_generated_wav(self):
        wav_list = sorted(glob.glob(self.generate_audio_path_no_suffix + "*_t.wav"))
        for audio_path in wav_list:
            sound = AudioSegment.from_wav(audio_path)
            self._play_manager.play(sound)

    def play_specific_generated_wav(self, audio_file):
        self._logger.info(f"Playing {audio_file}")
        sound = AudioSegment.from_wav(audio_file)
        self._play_manager.play(sound, non_stop_option=True)
        audio_file_duration = len(sound) / 1000
        time.sleep(audio_file_duration)
