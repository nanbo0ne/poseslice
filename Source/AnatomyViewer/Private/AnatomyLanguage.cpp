#include "AnatomyLanguage.h"
#include "HAL/PlatformMisc.h"
#include "Internationalization/Internationalization.h"
#include "Misc/ConfigCacheIni.h"

namespace
{
struct FEntry { const TCHAR* text[4]; };
const FEntry Catalog[] = {
    {{TEXT("主切面"), TEXT("Main plane"), TEXT("主切断面"), TEXT("주 절단면")}},
    {{TEXT("范围 · 无限平面"), TEXT("Extent · Infinite plane"), TEXT("範囲 · 無限平面"), TEXT("범위 · 무한 평면")}},
    {{TEXT("切面"), TEXT("Plane"), TEXT("切断面"), TEXT("절단면")}},
    {{TEXT(" · 关闭"), TEXT(" · Off"), TEXT(" · オフ"), TEXT(" · 꺼짐")}},
    {{TEXT(" · 启用"), TEXT(" · On"), TEXT(" · オン"), TEXT(" · 켜짐")}},
    {{TEXT("新增切面"), TEXT("Add plane"), TEXT("切断面を追加"), TEXT("절단면 추가")}},
    {{TEXT("删除切面"), TEXT("Delete plane"), TEXT("切断面を削除"), TEXT("절단면 삭제")}},
    {{TEXT("圆盘半径 %.1f cm"), TEXT("Disc radius %.1f cm"), TEXT("円盤半径 %.1f cm"), TEXT("원판 반경 %.1f cm")}},
    {{TEXT("隐藏一侧"), TEXT("Hide one side"), TEXT("片側を隠す"), TEXT("한쪽 숨기기")}},
    {{TEXT("扩大圆盘以完成分离"), TEXT("Enlarge the disc to complete separation."), TEXT("円盤を広げると分離できます。"), TEXT("분리하려면 원판을 넓히세요.")}},
    {{TEXT("请点选高亮截面"), TEXT("Click one highlighted outline."), TEXT("強調表示された輪郭を選択してください。"), TEXT("강조된 윤곽 하나를 선택하세요.")}},
    {{TEXT("光源 %d"), TEXT("Light %d"), TEXT("光源 %d"), TEXT("광원 %d")}},
    {{TEXT(" · 当前"), TEXT(" · Selected"), TEXT(" · 選択中"), TEXT(" · 선택됨")}},
    {{TEXT("切面旋转（°）"), TEXT("Plane rotation (°)"), TEXT("切断面の回転（°）"), TEXT("절단면 회전 (°)")}},
    {{TEXT("绕人体 Z 轴旋转。水平切面需先用 X 或 Y 倾斜。"), TEXT("Rotate about body Z. Tilt horizontal planes with X or Y first."), TEXT("人体のZ軸で回転。水平面は先にXかYで傾けます。"), TEXT("인체 Z축으로 회전합니다. 수평면은 먼저 X나 Y축으로 기울이세요.")}},
    {{TEXT("绕人体坐标轴旋转。可横向拖动或点击输入角度。"), TEXT("Drag sideways or click to enter an angle about a body axis."), TEXT("横にドラッグするか、クリックして人体軸の角度を入力します。"), TEXT("옆으로 끌거나 클릭하여 인체 축 기준 각도를 입력하세요.")}},
    {{TEXT("复位"), TEXT("Reset"), TEXT("リセット"), TEXT("초기화")}},
    {{TEXT("兼容"), TEXT("Basic"), TEXT("互換"), TEXT("호환")}},
    {{TEXT("标准"), TEXT("Standard"), TEXT("標準"), TEXT("표준")}},
    {{TEXT("光追"), TEXT("Ray tracing"), TEXT("レイトレ"), TEXT("레이 트레이싱")}},
    {{TEXT("自定义光源"), TEXT("Custom lights"), TEXT("カスタム照明"), TEXT("사용자 광원")}},
    {{TEXT("退出放置（Esc）"), TEXT("End placement (Esc)"), TEXT("配置終了（Esc）"), TEXT("배치 종료 (Esc)")}},
    {{TEXT("添加光源"), TEXT("Add light"), TEXT("光源を追加"), TEXT("광원 추가")}},
    {{TEXT("选择光源"), TEXT("Select light"), TEXT("光源を選択"), TEXT("광원 선택")}},
    {{TEXT("启用"), TEXT("Enabled"), TEXT("有効"), TEXT("활성화")}},
    {{TEXT("点光灯"), TEXT("Point light"), TEXT("点光源"), TEXT("점광원")}},
    {{TEXT("聚光灯"), TEXT("Spotlight"), TEXT("スポットライト"), TEXT("스포트라이트")}},
    {{TEXT("亮度（lm）"), TEXT("Flux (lm)"), TEXT("光束（lm）"), TEXT("광속 (lm)")}},
    {{TEXT("高度（cm）"), TEXT("Height (cm)"), TEXT("高さ（cm）"), TEXT("높이 (cm)")}},
    {{TEXT("灯光颜色（sRGB）"), TEXT("Light color (sRGB)"), TEXT("光源色（sRGB）"), TEXT("광원 색상 (sRGB)")}},
    {{TEXT("方位角（°）"), TEXT("Azimuth (°)"), TEXT("方位角（°）"), TEXT("방위각 (°)")}},
    {{TEXT("俯仰角（°）"), TEXT("Pitch (°)"), TEXT("仰角（°）"), TEXT("고도각 (°)")}},
    {{TEXT("外锥角（°）"), TEXT("Outer cone (°)"), TEXT("外側円錐角（°）"), TEXT("바깥 원뿔각 (°)")}},
    {{TEXT("删除所选光源"), TEXT("Delete selected light"), TEXT("選択した光源を削除"), TEXT("선택한 광원 삭제")}},
    {{TEXT(" · 开发构建"), TEXT(" · Development"), TEXT(" · 開発版"), TEXT(" · 개발 빌드")}},
    {{TEXT("中键拖动旋转 · Shift + 中键平移 · 滚轮缩放 · F 复位"), TEXT("Orbit: middle drag · Pan: Shift + middle · Zoom: wheel · F: reset"), TEXT("中ドラッグで回転 · Shift＋中で移動 · ホイールでズーム · Fでリセット"), TEXT("가운데 끌어 회전 · Shift+가운데 이동 · 휠 확대 · F 초기화")}},
    {{TEXT("左键或中键拖动旋转 · Shift + 中键平移 · 滚轮缩放 · F 复位"), TEXT("Orbit: left or middle drag · Pan: Shift + middle · Zoom: wheel · F: reset"), TEXT("左か中ドラッグで回転 · Shift＋中で移動 · ホイールでズーム · Fでリセット"), TEXT("왼쪽 또는 가운데 끌어 회전 · Shift+가운데 이동 · 휠 확대 · F 초기화")}},
    {{TEXT("放置中：地面按住左键，向上拖定高度后松开 · Esc 退出"), TEXT("Place: hold left on floor, drag up for height, release · Esc to exit"), TEXT("配置中：床で左ボタンを押し、上へドラッグして高さを決定 · Escで終了"), TEXT("배치 중: 바닥에서 왼쪽을 누르고 위로 끌어 높이 설정 · Esc 종료")}},
    {{TEXT("添加光源：地面按住左键，上拖定高后松开 · Esc 退出"), TEXT("Add light: press on floor, drag up for height, release · Esc to exit"), TEXT("照明追加：床で左ボタンを押し、上へドラッグして高さを決定 · Escで終了"), TEXT("광원 추가: 바닥을 누르고 위로 끌어 높이 설정 · Esc 종료")}},
    {{TEXT("切面手柄 · 左键沿彩环拖动旋转 · 拖箭头移动"), TEXT("Drag a colored ring to rotate the disc or an arrow to move it."), TEXT("色付きリングで切断面を回転、矢印で移動します。"), TEXT("색 고리를 끌어 원판을 회전하고 화살표를 끌어 이동하세요.")}},
    {{TEXT("伯劳医学"), TEXT("Bolao Medical"), TEXT("伯労医学"), TEXT("백로 의학")}},
    {{TEXT("女性解剖检查器"), TEXT("Female Anatomy Viewer"), TEXT("女性人体解剖ビューア"), TEXT("여성 인체 해부 뷰어")}},
    {{TEXT("无场景灯光"), TEXT("Unlit view"), TEXT("照明なし"), TEXT("조명 없음")}},
    {{TEXT("场景灯光 · %d%%"), TEXT("Scene lighting · %d%%"), TEXT("シーン照明 · %d%%"), TEXT("장면 조명 · %d%%")}},
    {{TEXT("模拟侧光和逆光穿过皮肤轮廓的效果。"), TEXT("Simulate light passing through skin at the silhouette."), TEXT("輪郭を透過する側光と逆光を再現します。"), TEXT("피부 윤곽을 투과하는 측광과 역광을 표현합니다.")}},
    {{TEXT("皮肤边缘透光"), TEXT("Skin rim transmission"), TEXT("皮膚輪郭の透過光"), TEXT("피부 윤곽 투과광")}},
    {{TEXT("透光强度 · %d%%"), TEXT("Transmission · %d%%"), TEXT("透過強度 · %d%%"), TEXT("투과 강도 · %d%%")}},
    {{TEXT("透光宽度比例 · %d%%"), TEXT("Rim width · %d%%"), TEXT("輪郭幅 · %d%%"), TEXT("윤곽 폭 · %d%%")}},
    {{TEXT("按局部轮廓调节。100% 对应试调时选定的宽度。"), TEXT("Adjust local rim width. 100% uses the reference width."), TEXT("輪郭幅を調整。100%で基準幅になります。"), TEXT("국소 윤곽 폭을 조정합니다. 100%는 기준 폭입니다.")}},
    {{TEXT("切面已关闭"), TEXT("Plane off"), TEXT("切断面オフ"), TEXT("절단면 꺼짐")}},
    {{TEXT("斜切"), TEXT("Oblique"), TEXT("斜断"), TEXT("사선")}},
    {{TEXT("分开"), TEXT("Separate"), TEXT("分離"), TEXT("분리")}},
    {{TEXT("剖切"), TEXT("Section"), TEXT("切断"), TEXT("절단")}},
    {{TEXT("关闭"), TEXT("Off"), TEXT("オフ"), TEXT("끄기")}},
    {{TEXT("显示半透明切面。拖彩色圆环绕切面当前的轴旋转，拖箭头沿人体轴移动。"), TEXT("Show the disc. Drag rings to rotate and arrows to move along body axes."), TEXT("円盤を表示。リングで回転し、矢印で人体の軸に沿って移動します。"), TEXT("원판을 표시합니다. 고리로 회전하고 화살표로 인체 축을 따라 이동합니다.")}},
    {{TEXT("显示切面　开"), TEXT("Disc guide on"), TEXT("円盤ガイド オン"), TEXT("원판 가이드 켜짐")}},
    {{TEXT("显示切面　关"), TEXT("Disc guide off"), TEXT("円盤ガイド オフ"), TEXT("원판 가이드 꺼짐")}},
    {{TEXT("翻转保留侧"), TEXT("Flip retained side"), TEXT("残す側を反転"), TEXT("남길 쪽 반전")}},
    {{TEXT("分开距离 %.1f cm"), TEXT("Separation %.1f cm"), TEXT("分離距離 %.1f cm"), TEXT("분리 거리 %.1f cm")}},
    {{TEXT("沿法线移动 · Z 高度 %.1f cm"), TEXT("Move along normal · Z %.1f cm"), TEXT("法線方向に移動 · Z %.1f cm"), TEXT("법선 방향 이동 · Z %.1f cm")}},
    {{TEXT("沿法线移动 · %c 位置 %.1f cm"), TEXT("Move along normal · %c %.1f cm"), TEXT("法線方向に移動 · %c %.1f cm"), TEXT("법선 방향 이동 · %c %.1f cm")}},
    {{TEXT("沿法线移动 · 偏移 %+.1f cm"), TEXT("Normal offset %+.1f cm"), TEXT("法線方向オフセット %+.1f cm"), TEXT("법선 오프셋 %+.1f cm")}},
    {{TEXT("在切口内侧补绘缺失的脂肪、筋膜和疏松结缔组织，保留可识别的管腔。骨髓随骨骼层显示。"), TEXT("Illustrate missing fat, fascia and loose connective tissue while preserving lumens. Marrow follows the bone layer."), TEXT("断面に脂肪・筋膜・疎性結合組織を補い、管腔を維持します。骨髄は骨格層に連動します。"), TEXT("절단면에 지방, 근막, 성긴결합조직을 보충하고 관강을 유지합니다. 골수는 뼈 층에 연동됩니다.")}},
    {{TEXT("近似填充（示意）"), TEXT("Approximate fill"), TEXT("近似充填（模式図）"), TEXT("근사 채움 (도식)")}},
    {{TEXT("开启后保持平面。关闭后仅让切面边缘呈浅凸弧，保留原有外形和切口轮廓。"), TEXT("Use flat caps. When off, round the edges slightly."), TEXT("端面を平らにします。オフでは縁をわずかに丸めます。"), TEXT("단면을 평평하게 합니다. 끄면 가장자리를 약간 둥글게 합니다.")}},
    {{TEXT("切面平滑"), TEXT("Flat caps"), TEXT("端面を平滑化"), TEXT("평평한 단면")}},
    {{TEXT("跟随当前选中的关节。未选关节时跟随骨盆。重新勾选可更换跟随部位。"), TEXT("Follow the selected joint, or pelvis if none. Toggle again to reattach."), TEXT("選択関節に追従。未選択なら骨盤に追従。再度オンにして変更します。"), TEXT("선택 관절을 따라갑니다. 미선택 시 골반을 따릅니다. 다시 켜서 대상을 바꾸세요.")}},
    {{TEXT("切面跟随 · {0}"), TEXT("Follow · {0}"), TEXT("追従 · {0}"), TEXT("따라가기 · {0}")}},
    {{TEXT("切面跟随人体"), TEXT("Attach plane to body"), TEXT("切断面を人体に追従"), TEXT("절단면 인체에 고정")}},
    {{TEXT("复位视角"), TEXT("Reset view"), TEXT("視点をリセット"), TEXT("시점 초기화")}},
    {{TEXT("复位剖切"), TEXT("Reset plane"), TEXT("切断面をリセット"), TEXT("절단면 초기화")}},
    {{TEXT("解剖层"), TEXT("Anatomical layers"), TEXT("解剖学的レイヤー"), TEXT("해부 구조 층")}},
    {{TEXT("正在检测本机画质…"), TEXT("Testing graphics…"), TEXT("画質を測定中…"), TEXT("그래픽 성능 측정 중…")}},
    {{TEXT("当前画质 · 光追"), TEXT("Quality · Ray tracing"), TEXT("画質 · レイトレ"), TEXT("화질 · 레이 트레이싱")}},
    {{TEXT("当前画质 · 标准"), TEXT("Quality · Standard"), TEXT("画質 · 標準"), TEXT("화질 · 표준")}},
    {{TEXT("当前画质 · 兼容"), TEXT("Quality · Basic"), TEXT("画質 · 互換"), TEXT("화질 · 호환")}},
    {{TEXT("重新检测"), TEXT("Retest"), TEXT("再測定"), TEXT("다시 측정")}},
    {{TEXT("显示摆姿势时使用的关节连线。"), TEXT("Show the joint connections used for posing."), TEXT("ポーズ用の関節の接続線を表示します。"), TEXT("포즈 관절의 연결선을 표시합니다.")}},
    {{TEXT("显示动作骨架"), TEXT("Show pose skeleton"), TEXT("ポーズ骨格を表示"), TEXT("포즈 골격 표시")}},
    {{TEXT("拖蓝点移动手脚或骨盆。拖绿菱形调肘膝，手脚留在原位。点选关节后拖圆环旋转。"), TEXT("Drag blue points to move hands, feet or pelvis. Green diamonds bend elbows and knees in place. Select a joint and drag its ring to rotate."), TEXT("青い点で手足・骨盤を移動。緑の菱形で手足を固定したまま肘・膝を調整。関節を選んでリングで回転します。"), TEXT("파란 점으로 손발과 골반을 이동합니다. 초록 마름모로 손발을 고정한 채 팔꿈치와 무릎을 조절합니다. 관절을 선택하고 고리를 끌어 회전하세요.")}},
    {{TEXT("头颈"), TEXT("Head and neck"), TEXT("頭頸部"), TEXT("머리와 목")}},
    {{TEXT("躯干"), TEXT("Trunk"), TEXT("体幹"), TEXT("몸통")}},
    {{TEXT("左臂"), TEXT("Left arm"), TEXT("左腕"), TEXT("왼팔")}},
    {{TEXT("右臂"), TEXT("Right arm"), TEXT("右腕"), TEXT("오른팔")}},
    {{TEXT("左腿"), TEXT("Left leg"), TEXT("左脚"), TEXT("왼다리")}},
    {{TEXT("右腿"), TEXT("Right leg"), TEXT("右脚"), TEXT("오른다리")}},
    {{TEXT("左手手指"), TEXT("Left fingers"), TEXT("左手の指"), TEXT("왼손 손가락")}},
    {{TEXT("右手手指"), TEXT("Right fingers"), TEXT("右手の指"), TEXT("오른손 손가락")}},
    {{TEXT("选择关节"), TEXT("Select joint"), TEXT("関節を選択"), TEXT("관절 선택")}},
    {{TEXT("屈曲"), TEXT("Flexion"), TEXT("屈曲"), TEXT("굽힘")}},
    {{TEXT("前臂旋转"), TEXT("Forearm rotation"), TEXT("前腕の回旋"), TEXT("아래팔 회전")}},
    {{TEXT("全身旋转"), TEXT("Rotate body"), TEXT("全身回転"), TEXT("전신 회전")}},
    {{TEXT("复位当前关节"), TEXT("Reset joint"), TEXT("関節をリセット"), TEXT("관절 초기화")}},
    {{TEXT("撤销姿势"), TEXT("Undo pose"), TEXT("ポーズを元に戻す"), TEXT("포즈 실행 취소")}},
    {{TEXT("姿势复位"), TEXT("Reset pose"), TEXT("ポーズをリセット"), TEXT("포즈 초기화")}},
    {{TEXT("单帧姿势"), TEXT("Single-frame pose"), TEXT("単一フレームのポーズ"), TEXT("단일 프레임 포즈")}},
    {{TEXT("%.3f / %.3f 秒"), TEXT("%.3f / %.3f s"), TEXT("%.3f / %.3f 秒"), TEXT("%.3f / %.3f 초")}},
    {{TEXT("上一帧"), TEXT("Previous"), TEXT("前フレーム"), TEXT("이전 프레임")}},
    {{TEXT("暂停"), TEXT("Pause"), TEXT("一時停止"), TEXT("일시 정지")}},
    {{TEXT("播放"), TEXT("Play"), TEXT("再生"), TEXT("재생")}},
    {{TEXT("下一帧"), TEXT("Next"), TEXT("次フレーム"), TEXT("다음 프레임")}},
    {{TEXT("匹配 FBX 骨链"), TEXT("Match FBX bones"), TEXT("FBX骨格を対応付け"), TEXT("FBX 뼈 연결")}},
    {{TEXT("自动匹配"), TEXT("Auto-match"), TEXT("自動対応"), TEXT("자동 연결")}},
    {{TEXT("不绑定"), TEXT("Unbound"), TEXT("割当なし"), TEXT("연결 안 함")}},
    {{TEXT("选择源骨骼"), TEXT("Select source bone"), TEXT("元のボーンを選択"), TEXT("원본 뼈 선택")}},
    {{TEXT("应用匹配"), TEXT("Apply mapping"), TEXT("対応を適用"), TEXT("연결 적용")}},
    {{TEXT("退出摆姿势"), TEXT("Exit posing"), TEXT("ポーズ編集を終了"), TEXT("포즈 편집 종료")}},
    {{TEXT("摆姿势"), TEXT("Pose"), TEXT("ポーズ編集"), TEXT("포즈 편집")}},
    {{TEXT("导入姿势／动画"), TEXT("Import pose / motion"), TEXT("ポーズ・動作を読込"), TEXT("포즈 / 동작 가져오기")}},
    {{TEXT("解剖"), TEXT("Anatomy"), TEXT("解剖"), TEXT("해부")}},
    {{TEXT("人偶兼容"), TEXT("Mannequin"), TEXT("人形互換"), TEXT("인형 호환")}},
    {{TEXT("当前显示：人偶兼容"), TEXT("View · Mannequin"), TEXT("表示 · 人形互換"), TEXT("보기 · 인형 호환")}},
    {{TEXT("当前显示：解剖"), TEXT("View · Anatomy"), TEXT("表示 · 解剖"), TEXT("보기 · 해부")}},
    {{TEXT("选择下一次导入 PEP 时如何应用姿势。"), TEXT("Choose how to apply the next PEP pose."), TEXT("次のPEPポーズの適用方法を選択します。"), TEXT("다음 PEP 포즈의 적용 방식을 선택하세요.")}},
    {{TEXT("自动"), TEXT("Automatic"), TEXT("自動"), TEXT("자동")}},
    {{TEXT("从站姿应用"), TEXT("Apply from standing"), TEXT("立位から適用"), TEXT("선 자세에서 적용")}},
    {{TEXT("叠加到当前姿势"), TEXT("Overlay current pose"), TEXT("現在のポーズに重ねる"), TEXT("현재 포즈에 중첩")}},
    {{TEXT("PEP · 从站姿应用"), TEXT("PEP · From standing"), TEXT("PEP · 立位から"), TEXT("PEP · 선 자세")}},
    {{TEXT("PEP · 叠加到当前姿势"), TEXT("PEP · Overlay pose"), TEXT("PEP · 重ね合わせ"), TEXT("PEP · 중첩")}},
    {{TEXT("PEP · 自动"), TEXT("PEP · Automatic"), TEXT("PEP · 自動"), TEXT("PEP · 자동")}},
    {{TEXT("控制接触挤压和关节弯曲产生的隆起。关闭后仍保留骨骼防穿出。"), TEXT("Simulate contact compression and joint bulging. Bone containment stays active."), TEXT("接触圧縮と屈曲時の膨らみを調整。オフでも骨の突出を防ぎます。"), TEXT("접촉 압박과 관절 굽힘 돌출을 조정합니다. 꺼도 뼈 돌출 방지는 유지됩니다.")}},
    {{TEXT("软组织挤压"), TEXT("Soft-tissue compression"), TEXT("軟部組織の圧縮"), TEXT("연조직 압박")}},
    {{TEXT("收起骨骼映射"), TEXT("Hide bone mapping"), TEXT("ボーン対応を閉じる"), TEXT("뼈 매핑 접기")}},
    {{TEXT("骨骼映射"), TEXT("Bone mapping"), TEXT("ボーン対応"), TEXT("뼈 매핑")}},
    {{TEXT("拇指"), TEXT("thumb"), TEXT("母指"), TEXT("엄지")}},
    {{TEXT("食指"), TEXT("index finger"), TEXT("示指"), TEXT("검지")}},
    {{TEXT("中指"), TEXT("middle finger"), TEXT("中指"), TEXT("중지")}},
    {{TEXT("无名指"), TEXT("ring finger"), TEXT("環指"), TEXT("약지")}},
    {{TEXT("小指"), TEXT("little finger"), TEXT("小指"), TEXT("소지")}},
    {{TEXT("全身"), TEXT("Whole body"), TEXT("全身"), TEXT("전신")}},
    {{TEXT("骨盆"), TEXT("Pelvis"), TEXT("骨盤"), TEXT("골반")}},
    {{TEXT("腰椎"), TEXT("Lumbar spine"), TEXT("腰椎"), TEXT("요추")}},
    {{TEXT("胸椎"), TEXT("Thoracic spine"), TEXT("胸椎"), TEXT("흉추")}},
    {{TEXT("胸腰交界"), TEXT("Thoracolumbar junction"), TEXT("胸腰椎移行部"), TEXT("흉요추 이행부")}},
    {{TEXT("眼球"), TEXT("eye"), TEXT("眼球"), TEXT("안구")}},
    {{TEXT("颈部"), TEXT("Neck"), TEXT("頸部"), TEXT("목")}},
    {{TEXT("头部"), TEXT("Head"), TEXT("頭部"), TEXT("머리")}},
    {{TEXT("下颌"), TEXT("Jaw"), TEXT("下顎"), TEXT("아래턱")}},
    {{TEXT("锁骨"), TEXT("clavicle"), TEXT("鎖骨"), TEXT("쇄골")}},
    {{TEXT("肩胛"), TEXT("scapula"), TEXT("肩甲骨"), TEXT("견갑골")}},
    {{TEXT("肩关节"), TEXT("shoulder"), TEXT("肩関節"), TEXT("어깨관절")}},
    {{TEXT("肘关节"), TEXT("elbow"), TEXT("肘関節"), TEXT("팔꿈치관절")}},
    {{TEXT("手腕"), TEXT("wrist"), TEXT("手関節"), TEXT("손목")}},
    {{TEXT("髋关节"), TEXT("hip"), TEXT("股関節"), TEXT("고관절")}},
    {{TEXT("膝关节"), TEXT("knee"), TEXT("膝関節"), TEXT("무릎관절")}},
    {{TEXT("脚踝"), TEXT("ankle"), TEXT("足関節"), TEXT("발목")}},
    {{TEXT("脚趾"), TEXT("toe"), TEXT("足趾"), TEXT("발가락")}},
    {{TEXT("左"), TEXT("Left "), TEXT("左"), TEXT("왼쪽 ")}},
    {{TEXT("右"), TEXT("Right "), TEXT("右"), TEXT("오른쪽 ")}},
    {{TEXT("腕掌关节"), TEXT("carpometacarpal joint"), TEXT("手根中手関節"), TEXT("손목손허리관절")}},
    {{TEXT("掌指关节"), TEXT("metacarpophalangeal joint"), TEXT("中手指節関節"), TEXT("손허리손가락관절")}},
    {{TEXT("近端指间关节"), TEXT("proximal interphalangeal joint"), TEXT("近位指節間関節"), TEXT("몸쪽손가락뼈사이관절")}},
    {{TEXT("指间关节"), TEXT("interphalangeal joint"), TEXT("指節間関節"), TEXT("손가락뼈사이관절")}},
    {{TEXT("远端指间关节"), TEXT("distal interphalangeal joint"), TEXT("遠位指節間関節"), TEXT("먼쪽손가락뼈사이관절")}},
    {{TEXT("躯干椎骨 "), TEXT("Trunk vertebra "), TEXT("体幹椎骨 "), TEXT("몸통 척추뼈 ")}},
    {{TEXT("颈段椎骨 "), TEXT("Cervical vertebra "), TEXT("頸椎 "), TEXT("목뼈 ")}},
    {{TEXT("皮肤"), TEXT("Skin"), TEXT("皮膚"), TEXT("피부")}},
    {{TEXT("眼睛与睫毛"), TEXT("Eyes and eyelashes"), TEXT("眼とまつ毛"), TEXT("눈과 속눈썹")}},
    {{TEXT("短发"), TEXT("Short hair"), TEXT("短髪"), TEXT("짧은 머리")}},
    {{TEXT("长发"), TEXT("Long hair"), TEXT("長髪"), TEXT("긴 머리")}},
    {{TEXT("肌肉"), TEXT("Muscles"), TEXT("筋肉"), TEXT("근육")}},
    {{TEXT("骨骼"), TEXT("Skeleton"), TEXT("骨格"), TEXT("골격")}},
    {{TEXT("乳房脂肪组织"), TEXT("Breast adipose tissue"), TEXT("乳房脂肪組織"), TEXT("유방 지방조직")}},
    {{TEXT("乳腺小叶"), TEXT("Mammary lobules"), TEXT("乳腺小葉"), TEXT("유선 소엽")}},
    {{TEXT("消化系统"), TEXT("Digestive system"), TEXT("消化器系"), TEXT("소화계")}},
    {{TEXT("呼吸系统"), TEXT("Respiratory system"), TEXT("呼吸器系"), TEXT("호흡계")}},
    {{TEXT("心脏"), TEXT("Heart"), TEXT("心臓"), TEXT("심장")}},
    {{TEXT("动脉"), TEXT("Arteries"), TEXT("動脈"), TEXT("동맥")}},
    {{TEXT("静脉"), TEXT("Veins"), TEXT("静脈"), TEXT("정맥")}},
    {{TEXT("淋巴系统"), TEXT("Lymphatic system"), TEXT("リンパ系"), TEXT("림프계")}},
    {{TEXT("神经系统"), TEXT("Nervous system"), TEXT("神経系"), TEXT("신경계")}},
    {{TEXT("大脑"), TEXT("Cerebrum"), TEXT("大脳"), TEXT("대뇌")}},
    {{TEXT("大脑（彩色分区）"), TEXT("Cerebrum (regions)"), TEXT("大脳（領域別）"), TEXT("대뇌 (영역별)")}},
    {{TEXT("小脑与其他脑部结构"), TEXT("Cerebellum and other brain structures"), TEXT("小脳とその他の脳構造"), TEXT("소뇌 및 기타 뇌 구조")}},
    {{TEXT("泌尿系统"), TEXT("Urinary system"), TEXT("泌尿器系"), TEXT("비뇨계")}},
    {{TEXT("生殖系统"), TEXT("Reproductive system"), TEXT("生殖器系"), TEXT("생식계")}},
    {{TEXT("皮下脂肪（示意）"), TEXT("Subcutaneous fat (illustrative)"), TEXT("皮下脂肪（模式図）"), TEXT("피하지방 (도식)")}},
    {{TEXT("骨髓与松质骨（示意）"), TEXT("Marrow and trabecular bone"), TEXT("骨髄と海綿骨"), TEXT("골수와 해면골")}},
    {{TEXT("现代客厅A · 日光"), TEXT("Living room A · Daylight"), TEXT("リビングA · 日光"), TEXT("거실 A · 주광")}},
    {{TEXT("现代客厅B · 夕阳"), TEXT("Living room B · Sunset"), TEXT("リビングB · 夕日"), TEXT("거실 B · 석양")}},
    {{TEXT("单光线A"), TEXT("Single light A"), TEXT("単一光源A"), TEXT("단일 광원 A")}},
    {{TEXT("单光线B"), TEXT("Single light B"), TEXT("単一光源B"), TEXT("단일 광원 B")}},
    {{TEXT("无光照检查"), TEXT("Unlit inspection"), TEXT("無照明検査"), TEXT("무조명 검사")}},
    {{TEXT("医院解剖室"), TEXT("Dissection room"), TEXT("病院解剖室"), TEXT("병원 해부실")}},
    {{TEXT("中性检查棚"), TEXT("Neutral studio"), TEXT("検査スタジオ"), TEXT("중성광 스튜디오")}},
    {{TEXT("缺少已构建的解剖资源。请先运行构建脚本。"), TEXT("Anatomy assets missing. Run the build script."), TEXT("解剖データがありません。ビルドを実行してください。"), TEXT("해부 자료가 없습니다. 빌드 스크립트를 실행하세요.")}},
    {{TEXT("环境清单缺少场景列表。"), TEXT("Scene list missing from manifest."), TEXT("環境一覧にシーンがありません。"), TEXT("환경 목록에 장면이 없습니다.")}},
    {{TEXT("环境资源清单格式无效。"), TEXT("Invalid scene manifest."), TEXT("環境一覧の形式が無効です。"), TEXT("환경 목록 형식이 잘못되었습니다.")}},
    {{TEXT("没有找到完整的四场景资源。"), TEXT("Missing one or more of the four scenes."), TEXT("4シーンの素材が揃っていません。"), TEXT("네 장면 중 누락된 자료가 있습니다.")}},
    {{TEXT("网格文件无法读取：%s"), TEXT("Cannot read mesh: %s"), TEXT("メッシュ読込失敗：%s"), TEXT("메시를 읽을 수 없음: %s")}},
    {{TEXT("网格长度无效：%s"), TEXT("Invalid mesh length: %s"), TEXT("メッシュ長が無効：%s"), TEXT("메시 길이 오류: %s")}},
    {{TEXT("网格索引超出范围：%s"), TEXT("Mesh index out of range: %s"), TEXT("メッシュ索引範囲外：%s"), TEXT("메시 인덱스 범위 오류: %s")}},
    {{TEXT("骨骼名称重复，请选择完整路径：%s"), TEXT("Duplicate bone name. Select full path: %s"), TEXT("骨名が重複。完全パスを選択：%s"), TEXT("뼈 이름 중복. 전체 경로를 선택하세요: %s")}},
    {{TEXT("骨骼映射无效或重复：%s"), TEXT("Invalid or duplicate mapping: %s"), TEXT("無効または重複した対応：%s"), TEXT("잘못되었거나 중복된 매핑: %s")}},
    {{TEXT("请选择 FBX 动作文件。"), TEXT("Select an FBX motion file."), TEXT("FBX動作ファイルを選んでください。"), TEXT("FBX 동작 파일을 선택하세요.")}},
    {{TEXT("无法打开 FBX 文件。"), TEXT("Cannot open FBX file."), TEXT("FBXファイルを開けません。"), TEXT("FBX 파일을 열 수 없습니다.")}},
    {{TEXT("无法读取 FBX："), TEXT("Cannot read FBX: "), TEXT("FBX読込失敗："), TEXT("FBX 읽기 실패: ")}},
    {{TEXT("文件内容不是有效的 FBX 格式。"), TEXT("Invalid FBX format."), TEXT("FBX形式が無効です。"), TEXT("FBX 형식이 잘못되었습니다.")}},
    {{TEXT("FBX 无可播放动画。文件中没有动画关键帧。"), TEXT("No playable FBX animation. No keyframes found."), TEXT("再生できるFBXアニメーションがありません。キーフレームがありません。"), TEXT("재생 가능한 FBX 애니메이션이 없습니다. 키프레임이 없습니다.")}},
    {{TEXT("没有找到可匹配的人体骨骼。可尝试手动映射骨骼。"), TEXT("No matching bones. Try manual bone mapping."), TEXT("対応する骨がありません。手動で対応付けてください。"), TEXT("일치하는 뼈가 없습니다. 수동 매핑을 시도하세요.")}},
    {{TEXT("FBX 无可播放动画。需要已映射骨骼的动作关键帧。"), TEXT("No playable FBX animation. Mapped bones need keyframes."), TEXT("再生できるFBXアニメーションがありません。対応ボーンにキーフレームが必要です。"), TEXT("재생 가능한 FBX 애니메이션이 없습니다. 매핑된 뼈에 키프레임이 필요합니다.")}},
    {{TEXT("无法读取动作轨道："), TEXT("Cannot read motion track: "), TEXT("動作トラック読込失敗："), TEXT("동작 트랙 읽기 실패: ")}},
    {{TEXT("无法读取 PEP 文件，或文件大小超出支持范围。"), TEXT("Cannot read PEP or file exceeds size limit."), TEXT("PEP読込失敗またはサイズ超過。"), TEXT("PEP를 읽을 수 없거나 크기 제한을 초과했습니다.")}},
    {{TEXT("PEP 文件包含不支持的 XML 结构。"), TEXT("Unsupported PEP XML structure."), TEXT("非対応のPEP XML構造です。"), TEXT("지원하지 않는 PEP XML 구조입니다.")}},
    {{TEXT("无法识别此 PEP。支持 Pose Studio 1.0.0 的静态姿势文件。"), TEXT("Unrecognized PEP. Use a Pose Studio 1.0.0 static pose."), TEXT("未対応のPEPです。Pose Studio 1.0.0の静止ポーズに対応します。"), TEXT("PEP를 인식할 수 없습니다. Pose Studio 1.0.0 정적 포즈를 사용하세요.")}},
    {{TEXT("PEP 关节 %s 的旋转无效，或同名关节重复。"), TEXT("Invalid rotation or duplicate PEP joint: %s"), TEXT("回転無効またはPEP関節重複：%s"), TEXT("잘못된 회전 또는 중복 PEP 관절: %s")}},
    {{TEXT("PEP 中没有可匹配的标准人体关节。"), TEXT("No compatible human joints in PEP."), TEXT("PEPに対応する人体関節がありません。"), TEXT("PEP에 호환 인체 관절이 없습니다.")}},
    {{TEXT("人体绑定数据无法读取"), TEXT("Cannot read rig data"), TEXT("人体リグを読み込めません"), TEXT("리깅 자료를 읽을 수 없음")}},
    {{TEXT("人体绑定的关节层级无效"), TEXT("Invalid rig hierarchy"), TEXT("関節階層が無効です"), TEXT("관절 계층이 잘못됨")}},
    {{TEXT("绑定关节坐标无效：%s"), TEXT("Invalid rig coordinates: %s"), TEXT("関節座標が無効：%s"), TEXT("잘못된 관절 좌표: %s")}},
    {{TEXT("解剖部件与绑定权重不匹配：%s"), TEXT("Anatomy part and weights mismatch: %s"), TEXT("解剖部品とウェイトが不一致：%s"), TEXT("해부 부위와 가중치 불일치: %s")}},
    {{TEXT("人偶外壳无法生成"), TEXT("Cannot build mannequin shell"), TEXT("人形の外殻を生成できません"), TEXT("인형 외피 생성 실패")}},
    {{TEXT("请选择 FBX 或 PEP 文件"), TEXT("Select an FBX or PEP file"), TEXT("FBXかPEPを選択してください"), TEXT("FBX 또는 PEP 파일을 선택하세요")}},
    {{TEXT("正在读取 PEP 姿势"), TEXT("Loading PEP pose"), TEXT("PEPポーズを読込中"), TEXT("PEP 포즈 읽는 중")}},
    {{TEXT("正在读取 FBX 动作"), TEXT("Loading FBX motion"), TEXT("FBX動作を読込中"), TEXT("FBX 동작 읽는 중")}},
    {{TEXT("已应用静态 PEP · %d 个关节"), TEXT("PEP applied · %d joints"), TEXT("PEP適用 · %d 関節"), TEXT("PEP 적용 · 관절 %d개")}},
    {{TEXT("已导入 %d 段 FBX 动作"), TEXT("Imported %d FBX clips"), TEXT("FBX動作 %d 件を読込"), TEXT("FBX 동작 %d개 가져옴")}},
    {{TEXT("%s · %d 个关节"), TEXT("%s · %d joints"), TEXT("%s · %d 関節"), TEXT("%s · 관절 %d개")}},
    {{TEXT("已叠加 PEP"), TEXT("PEP overlaid"), TEXT("PEPを重ね合わせ"), TEXT("PEP 중첩됨")}},
    {{TEXT("已从站姿应用 PEP"), TEXT("PEP applied from standing"), TEXT("立位からPEPを適用"), TEXT("선 자세에서 PEP 적용")}},
    {{TEXT(" · 触发限位 "), TEXT(" · Joint limits: "), TEXT(" · 関節制限："), TEXT(" · 관절 제한: ")}},
    {{TEXT("%d 个相交部位含开放轮廓，细节待校正"), TEXT("%d intersected parts have open contours"), TEXT("%d 個の部位に開いた輪郭があります"), TEXT("절단 부위 %d곳에 열린 윤곽이 있습니다")}},
    {{TEXT("姿势预览，暂停后更新切面"), TEXT("Pose preview. Pause to update sections."), TEXT("ポーズプレビュー。一時停止すると断面を更新します。"), TEXT("포즈 미리보기. 정지하면 단면을 갱신합니다.")}},
    {{TEXT("正在计算两侧切面"), TEXT("Calculating both faces…"), TEXT("両側の断面を計算中…"), TEXT("양쪽 단면 계산 중…")}},
    {{TEXT("正在计算切面"), TEXT("Calculating section…"), TEXT("断面を計算中…"), TEXT("단면 계산 중…")}},
    {{TEXT("姿势与动画（FBX、PEP）"), TEXT("Poses and motions (FBX, PEP)"), TEXT("ポーズと動作（FBX、PEP）"), TEXT("포즈와 동작 (FBX, PEP)")}},
    {{TEXT("FBX 动画或姿势"), TEXT("FBX motion or pose"), TEXT("FBX動作またはポーズ"), TEXT("FBX 동작 또는 포즈")}},
    {{TEXT("Clip Studio 静态姿势"), TEXT("Clip Studio static pose"), TEXT("Clip Studio 静止ポーズ"), TEXT("Clip Studio 정적 포즈")}},
    {{TEXT("导入姿势或动画"), TEXT("Import a pose or motion"), TEXT("ポーズまたは動作を読み込む"), TEXT("포즈 또는 동작 가져오기")}},
};
const TCHAR* Cultures[]{TEXT("zh-Hans"),TEXT("en"),TEXT("ja"),TEXT("ko")};
const TCHAR* Names[]{TEXT("简体中文"),TEXT("English"),TEXT("日本語"),TEXT("한국어")};
int ActiveLanguage=1;

int CultureIndex(const FString& tag)
{
    FString language=tag.ToLower();
    if(language.StartsWith(TEXT("zh")))return 0;
    if(language.StartsWith(TEXT("ja")))return 2;
    if(language.StartsWith(TEXT("ko")))return 3;
    return 1;
}

// Capture the values in a formatted Chinese message. Reuse them verbatim in translation.
void Tokens(const FString& format,TArray<FString>& literal,TArray<TCHAR>& types)
{
    int start=0;
    for(int i=0;i<format.Len();++i)
    {
        if(format[i]!=TCHAR('%'))continue;
        if(i+1<format.Len() && format[i+1]==TCHAR('%')){++i;continue;}
        int j=i+1;
        while(j<format.Len() && !FChar::IsAlpha(format[j]))++j;
        if(j==format.Len())break;
        literal.Add(format.Mid(start,i-start).Replace(TEXT("%%"),TEXT("%")));
        types.Add(format[j]);start=j+1;i=j;
    }
    literal.Add(format.Mid(start).Replace(TEXT("%%"),TEXT("%")));
}
}
int CurrentAnatomyLanguage(){return ActiveLanguage;}
const TCHAR* AnatomyLanguageName(int i){return Names[FMath::Clamp(i,0,3)];}
void SetAnatomyLanguage(int i,bool persist)
{
    ActiveLanguage=FMath::Clamp(i,0,3);
    FInternationalization::Get().SetCurrentCulture(Cultures[ActiveLanguage]);
    if(persist)
    {
        GConfig->SetString(TEXT("AnatomyViewer.Display"),TEXT("Language"),Cultures[ActiveLanguage],GGameUserSettingsIni);
        GConfig->Flush(false,GGameUserSettingsIni);
    }
}
void InitAnatomyLanguage()
{
    FString tag=FPlatformMisc::GetDefaultLanguage();
    FString saved;
    if(GConfig->GetString(TEXT("AnatomyViewer.Display"),TEXT("Language"),saved,GGameUserSettingsIni))tag=saved;
    SetAnatomyLanguage(CultureIndex(tag),false);
}
FString Tr(const FString& source)
{
    if(ActiveLanguage==0 || source.IsEmpty())return source;
    for(const auto& entry:Catalog)if(source==entry.text[0])return entry.text[ActiveLanguage];
    bool han=false; for(TCHAR c:source) if(c>=0x3400 && c<=0x9fff){han=true;break;}
    if(!han)return source;
    const FString limit=TEXT(" · 触发限位 ");
    int at=source.Find(limit);
    if(at>=0)return Tr(source.Left(at))+Tr(limit)+source.Mid(at+limit.Len());
    for(const auto& entry:Catalog)
    {
        FString format(entry.text[0]);
        if(!format.Contains(TEXT("%")))continue;
        TArray<FString> parts,values;TArray<TCHAR> types;
        Tokens(format,parts,types);
        if(types.IsEmpty() || !source.StartsWith(parts[0]))continue;
        int pos=parts[0].Len();
        for(int k=0;k<types.Num();++k)
        {
            const FString& next=parts[k+1];
            int end=next.IsEmpty()?source.Len():source.Find(next,ESearchCase::CaseSensitive,ESearchDir::FromStart,pos);
            if(end<pos)break;
            auto arg=source.Mid(pos,end-pos);
            if(types[k]!=TCHAR('s') && types[k]!=TCHAR('c') && !arg.IsNumeric())break;
            values.Add(arg);pos=end+next.Len();
        }
        if(values.Num()!=types.Num() || pos!=source.Len())continue;
        parts.Reset();types.Reset();Tokens(entry.text[ActiveLanguage],parts,types);
        FString result=parts[0];
        for(int j=0;j<values.Num();++j)result+=(format.StartsWith(TEXT("%s ·")) && j==0 ? Tr(values[j]) : values[j])+parts[j+1];
        return result;
    }
    // Some parsers provide a native diagnostic after a localizable prefix.
    for(const auto& entry:Catalog)
    {
        FString prefix(entry.text[0]);
        if(prefix.EndsWith(TEXT("：")) && source.StartsWith(prefix))
            return FString(entry.text[ActiveLanguage])+source.Mid(prefix.Len());
    }
    return source;
}
