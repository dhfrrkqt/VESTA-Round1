import cv2

cap = cv2.VideoCapture(2, cv2.CAP_V4L2)   # 위 결과에 맞는 번호로 변경
while True:
    ret, frame = cap.read()
    if not ret:
        break
    cv2.imshow('robot cam', frame)
    if cv2.waitKey(1) & 0xFF == ord('q'):
        break
cap.release()
cv2.destroyAllWindows()