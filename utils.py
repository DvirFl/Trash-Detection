"""
This module provides utility functions for various tasks such as data conversion, file manipulation, and text processing.
"""
import json
import os
import random
import copy
import shutil
import numpy as np
import re
from pytubefix import YouTube
from pytubefix.cli import on_progress

def convert_coco_to_yolo(dataset_path, coco_annotation_path, yolo_annotation_path, image_dir):
    """Converts COCO annotations to YOLO format."""
    with open(dataset_path, 'r') as f:
        coco_annotations = json.load(f)

    yolo_annotations = []
    for annotation in coco_annotations['annotations']:
        image_id = annotation['image_id']
        category_id = annotation['category_id']
        bbox = annotation['bbox']  # [x_min, y_min, width, height]
        x_center = (bbox[0] + bbox[2] / 2) / coco_annotations['images'][image_id -1]['width']
        y_center = (bbox[1] + bbox[3] / 2) / coco_annotations['images'][image_id -1]['height']
        width = bbox[2] / coco_annotations['images'][image_id -1]['width']
        height = bbox[3] / coco_annotations['images'][image_id -1]['height']
        yolo_annotations.append([image_id -1, x_center, y_center, width, height, category_id -1])

    with open(yolo_annotation_path, 'w') as f:
        json.dump(yolo_annotations, f)

    # Create labels.txt
    labels = set()
    for annotation in coco_annotations['annotations']:
        labels.add(annotation['category_id'])
    with open(os.path.join(image_dir, 'labels.txt'), 'w') as f:
        for label in sorted(list(labels)):
            f.write(str(label -1) + '\n')

def split_dataset(dataset_path, test_percentage=15, val_percentage=15, nr_trials=10):
    with open(dataset_path, 'r') as f:
        dataset = json.load(f)

    anns = dataset['annotations']
    scene_anns = dataset['scene_annotations']
    imgs = dataset['images']
    nr_images = len(imgs)

    nr_testing_images = int(nr_images * test_percentage * 0.01 + 0.5)
    nr_nontraining_images = int(nr_images * (test_percentage + val_percentage) * 0.01 + 0.5)

    for i in range(nr_trials):
        random.shuffle(imgs)

        train_set = {
            'info': None,
            'images': [],
            'annotations': [],
            'scene_annotations': [],
            'licenses': [],
            'categories': [],
            'scene_categories': [],
        }
        train_set['info'] = dataset['info']
        train_set['categories'] = dataset['categories']
        train_set['scene_categories'] = dataset['scene_categories']

        val_set = copy.deepcopy(train_set)
        test_set = copy.deepcopy(train_set)

        test_set['images'] = imgs[0:nr_testing_images]
        val_set['images'] = imgs[nr_testing_images:nr_nontraining_images]
        train_set['images'] = imgs[nr_nontraining_images:nr_images]

        test_img_ids, val_img_ids, train_img_ids = [], [], []
        for img in test_set['images']:
            test_img_ids.append(img['id'])

        for img in val_set['images']:
            val_img_ids.append(img['id'])

        for img in train_set['images']:
            train_img_ids.append(img['id'])

        for ann in anns:
            if ann['image_id'] in test_img_ids:
                test_set['annotations'].append(ann)
            elif ann['image_id'] in val_img_ids:
                val_set['annotations'].append(ann)
            elif ann['image_id'] in train_img_ids:
                train_set['annotations'].append(ann)

        for ann in scene_anns:
            if ann['image_id'] in test_img_ids:
                test_set['scene_annotations'].append(ann)
            elif ann['image_id'] in val_img_ids:
                test_set['scene_annotations'].append(ann)
            elif ann['image_id'] in train_img_ids:
                train_set['scene_annotations'].append(ann)

        ann_train_out_path = f'data/annotations_{i}_train.json'
        ann_val_out_path = f'data/annotations_{i}_val.json'
        ann_test_out_path = f'data/annotations_{i}_test.json'

        os.makedirs('data', exist_ok=True)

        with open(ann_train_out_path, 'w+') as f:
            json.dump(train_set, f)

        with open(ann_val_out_path, 'w+') as f:
            json.dump(val_set, f)

        with open(ann_test_out_path, 'w+') as f:
            json.dump(test_set, f)

        image_dir = 'data/images'
        os.makedirs(image_dir, exist_ok=True)
        convert_coco_to_yolo(dataset_path,ann_train_out_path, f'{image_dir}/train_{i}.json', image_dir)
        convert_coco_to_yolo(dataset_path,ann_val_out_path, f'{image_dir}/val_{i}.json', image_dir)
        convert_coco_to_yolo(dataset_path,ann_test_out_path, f'{image_dir}/test_{i}.json', image_dir)


def copy_files(filename_list, image_dest, label_dest):
    """
    Copies files from a source directory to a destination directory.
    """
    with open(filename_list, 'r') as f:
        for line in f:
            jpg_file, txt_file = line.strip().split()
            jpg_source = jpg_source.replace('/','\\')
            txt_source = txt_source.replace('/','\\')
            head, sep, jpg_file_name = jpg_source.split('\\')
            head, sep, txt_file_name = txt_source.split('\\')
            # jpg_source = os.path.join('data', jpg_source)
            # txt_source = os.path.join('data', txt_source)
            jpg_destination = os.path.join(image_dest, jpg_file)
            txt_destination = os.path.join(label_dest, txt_file)

            try:
                shutil.copy2(jpg_source, jpg_destination)
                shutil.copy2(txt_source, txt_destination)
                print(f"Copied {jpg_source} to {jpg_destination} and {txt_source} to {txt_destination}")
            except FileNotFoundError:
                print(f"Error: File not found: {jpg_source} or {txt_source}")
            except Exception as e:
                print(f"An error occurred: {e}")

def coco_to_yolo(x1, y1, w, h, image_w, image_h):
    """
    Converts COCO bounding box coordinates to YOLO format.
    """
    return [((2*x1 + w)/(2*image_w)) , ((2*y1 + h)/(2*image_h)), w/image_w, h/image_h]

def coco91_to_coco80_class():
    """Converts COCO 91-class index (paper) to 80-class index (2014 challenge)."""
    return [
        0,
        1,
        2,
        3,
        4,
        5,
        6,
        7,
        8,
        9,
        10,
        None,
        11,
        12,
        13,
        14,
        15,
        16,
        17,
        18,
        19,
        20,
        21,
        22,
        23,
        None,
        24,
        25,
        None,
        None,
        26,
        27,
        28,
        29,
        30,
        31,
        32,
        33,
        34,
        35,
        36,
        37,
        38,
        39,
        None,
        40,
        41,
        42,
        43,
        44,
        45,
        46,
        47,
        48,
        49,
        50,
        51,
        52,
        53,
        54,
        55,
        56,
        57,
        58,
        59,
        None,
        60,
        None,
        None,
        61,
        None,
        62,
        63,
        64,
        65,
        66,
        67,
        68,
        69,
        70,
        71,
        72,
        None,
        73,
        74,
        75,
        76,
        77,
        78,
        79,
        None,
    ]

def modify_json_data(data, object_key):
    """Pads numeric values in the specified object to six digits.

    Args:
        data: The JSON data (dictionary).
        object_key: The key of the object to modify.

    Returns:
        The modified JSON data, or None if an error occurs.
    """
    try:
        if 'images' not in data:
            print(f"Error: Object key 'images' not found in JSON data.")
            return None

        # if object_key not in data:
        #     print(f"Error: Object key '{object_key}' not found in JSON data.")
        #     return None

        obj = data['images']
        for idx, item in enumerate(obj):
            if object_key in item:
                # item = dict.fromkeys(item)
                item['file_name'] = "images/{:06d}".format(int(idx)) + ".jpg"
                obj[idx] = item
        
        # if not isinstance(obj, dict):
        #     print(f"Error: Object '{object_key}' is not a dictionary.")
        #     return None

        # for key, value in obj.items():
        #     if isinstance(value, (int, float)):
        #         obj[key] = "{:06d}".format(int(value))  # Pad to 6 digits

        return data
    except Exception as e:
        print(f"An error occurred: {e}")
        return None


def modify_json_file(file_path="C:\\CodeProjects\\Trash Detection\\data\\annotations.json", object_key="file_name"):
    """Modifies a JSON file by padding numeric values.

    Args:
        file_path: Path to the JSON file.
        object_key: Key of the object to modify.

    Returns:
        True if successful, False otherwise.
    """
    if not os.path.exists(file_path):
        print(f"Error: File not found at {file_path}")
        return False

    try:
        with open(file_path, 'r') as f:
            data = json.load(f)

        modified_data = modify_json_data(data, object_key)
        if modified_data:
            with open(file_path, 'w') as f:
                json.dump(modified_data, f, indent=4)
            return True
        else:
            return False
    except json.JSONDecodeError as e:
        print(f"Error decoding JSON: {e}")
        return False
    except Exception as e:
        print(f"An unexpected error occurred: {e}")
        return False

def remove_duplicates(text):
    """
    Removes duplicate words from a string.
    """
    words = text.split()
    unique_words = []
    for word in words:
        if word not in unique_words:
            unique_words.append(word)
    return " ".join(unique_words)

def remove_substrings(text, substrings):
    """
    Removes substrings from a string.
    """
    for substring in substrings:
        text = text.replace(substring, "")
    return text

def process_text(text, substrings):
    """
    Processes text by removing duplicates and substrings.
    """
    text = remove_duplicates(text)
    text = remove_substrings(text, substrings)
    return text

def download_video(url, resolution='highest'):
    try:
        yt = YouTube(url, on_progress_callback = on_progress)
        stream = yt.streams.filter(progressive=True, file_extension='mp4').order_by('resolution').desc()
        if resolution == 'highest':
            selected_stream = stream.first()
        else:
            selected_stream = stream.filter(res=resolution).first()
        if selected_stream:
            print(f"Downloading: {yt.title}")
            selected_stream.download(output_path=f"C:/Code Projects/Trash Detection/data/videos/")
            print(f"Download complete: {yt.title}")
        else:
            print(f"No stream found with resolution: {resolution}")
    except Exception as e:
        print(f"An error occurred: {e}")
