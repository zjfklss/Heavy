import cv2, yaml
from pathlib import Path
from arm_exchange_core.perception.detector import YoloHRNetBackend
cfg = yaml.safe_load(open('core/arm_exchange_core/system_config.yaml'))
dc = dict(cfg['perception']['pipeline']['keypoint_detector']); dc.pop('schema', None)
dc['yolo_model'] = Path(dc['yolo_model']); dc['hrnet_model'] = Path(dc['hrnet_model'])
det = YoloHRNetBackend(**dc)
img = cv2.imread('/workspace/RM/sim2027/ore_frame.png')
obs = det.detect(img)
print("names", obs.keypoint_names)
for n, p, s in zip(obs.keypoint_names, obs.keypoints_2d, obs.confidences):
    print(f"{n:10s} {p[0]:7.2f} {p[1]:7.2f} score={s:.3f}")
out = img.copy()
for n, p, s in zip(obs.keypoint_names, obs.keypoints_2d, obs.confidences):
    cv2.circle(out, (int(round(p[0])), int(round(p[1]))), 3, (0, 0, 255), -1)
    cv2.putText(out, n, (int(p[0])+4, int(p[1])), cv2.FONT_HERSHEY_SIMPLEX, 0.35, (0, 255, 0), 1)
cv2.imwrite('/workspace/RM/sim2027/ore_kpts.png', out)
