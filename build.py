#!/usr/bin/env python3
"""stages.html 생성기.

카테고리 > 단계 > 세부·오류 구조의 데이터를 아래 CATEGORIES에 적고,
각 단계의 코드는 실제 파일에서 읽어 그대로 넣는다 (코드를 고치면 다시 실행만 하면 된다).
사용: python3 build.py   -> stages.html 생성
"""
import html
import os

HERE = os.path.dirname(os.path.abspath(__file__))
FW = '/home/kim/stm32_project/mecanum_robot_project'
WS = '/home/kim/robot_ros2_ws'
TEST = '/home/kim/slam_test_tmp'

STATUS = {
    'ok': ('완료', 'ok'),
    'warn': ('문제 있음', 'warn'),
    'test': ('시험만 됨', 'test'),
    'todo': ('예정', 'todo'),
    'wip': ('진행 중', 'warn'),
    'fixed': ('해결', 'ok'),
    'open': ('미해결', 'warn'),
}

# 작성 구분
BY_CLAUDE = 'Claude 작성'
BY_SHARED = '사용자 원본 + Claude 수정'
BY_CUBE = 'CubeMX 생성 + Claude 수정'


def code(label, path, lang, by, explain):
    return {'label': label, 'path': path, 'lang': lang, 'by': by, 'explain': explain}


CATEGORIES = [
    # ------------------------------------------------------------------ MCU
    {
        'id': 'MCU', 'title': 'MCU', 'sub': 'STM32 펌웨어 · 모터 구동',
        'desc': 'NUCLEO-F446RE가 바퀴 4개의 속도 제어, 엔코더 적분, 메카넘 기구학, ROS와의 serial 통신을 맡는다.',
        'stages': [
            {
                'id': 'MCU-1', 'title': '메카넘 기구학과 바퀴 속도 제어', 'status': 'ok', 'date': '2026-11-25',
                'summary': '''
<p>로봇 속도 명령(앞 <code>V</code>, 옆 <code>VY</code>, 회전 <code>W</code>)을 바퀴 4개 목표 속도로 바꾸고(역기구학),
바퀴마다 PI 제어로 그 속도를 맞춘다. 반대로 바퀴 4개가 실제로 간 거리로 로봇 위치를 적분한다(순기구학).</p>
<ul>
<li>회전 반경 <code>k = (윤거 + 축거) / 2 = 175.95 mm</code>. 2026-12-08 IMU 360° 비교에서 엔코더와 0.27% 차이로 확인.</li>
<li>바퀴를 띄운 시험에서 4바퀴 부호 정상, 바닥에서 <code>VY=+80</code>이면 왼쪽으로 이동(X자 롤러 배치 확인).</li>
<li>직진·옆 이동 중에는 heading hold가 엔코더와 IMU yaw로 방향을 붙잡는다.</li>
</ul>''',
                'issues': [
                    {'title': '오른쪽 횡이동에서 heading 보정량이 큼', 'status': 'open',
                     'symptom': '오른쪽으로 옆 이동할 때 telemetry <code>H</code>(보정 각속도)가 다른 방향보다 크게 나온다.',
                     'cause': '아직 확인 전. 바퀴별 바닥 접촉·하중 차이(아래 MCU-4의 FL/RR 미끄러짐과 같은 원인일 가능성)로 추정.',
                     'fix': '실측 게이트에서 바퀴 접촉 확인 후 다시 측정한다.'},
                ],
                'code': [
                    code('robot_control.c — 기구학·heading hold', f'{FW}/Core/Src/robot_control.c', 'c', BY_CLAUDE, '''
<h4>무엇을 하나</h4>
<p>로봇 전체 단위의 계산을 모은 파일이다. 바퀴 하나의 제어는 <code>motor_control.c</code>에 맡기고,
여기서는 "로봇이 이렇게 움직이려면 바퀴 4개가 각각 얼마로 돌아야 하나"와 그 반대를 계산한다.</p>
<h4>핵심 1 — 역기구학 <code>Robot_SetVelocity</code></h4>
<pre><code class="language-c">target[WHEEL_FL] = vx - vy - turn;
target[WHEEL_FR] = vx + vy + turn;
target[WHEEL_RL] = vx + vy - turn;
target[WHEEL_RR] = vx - vy + turn;   // turn = w * k</code></pre>
<ul>
<li>메카넘 롤러가 45°로 붙어 있어서, 바퀴가 돌면 앞뒤 힘과 옆 힘이 같이 생긴다. 대각선 바퀴(FL↔RR, FR↔RL)는 옆 힘 방향이 같다.</li>
<li>그래서 옆으로 가려면(<code>vy</code>) 한 대각선 쌍은 앞으로, 다른 쌍은 뒤로 돌린다. 회전(<code>turn</code>)은 왼쪽 두 바퀴와 오른쪽 두 바퀴를 반대로 돌린다.</li>
<li>한 바퀴라도 속도 제한을 넘으면 4바퀴를 <b>같은 비율로</b> 줄인다. 하나만 자르면 바퀴 속도 비율이 깨져서 진행 방향이 틀어지기 때문이다.</li>
</ul>
<h4>핵심 2 — 순기구학 <code>Robot_Update</code></h4>
<pre><code class="language-c">dx   = 0.25 * (fl + fr + rl + rr);
dy   = 0.25 * (-fl + fr + rl - rr);
dyaw = 0.25 * (-fl + fr - rl + rr) / k;</code></pre>
<ul>
<li>역기구학 식을 거꾸로 푼 것이다. 바퀴 4개의 이번 주기 이동 거리로 로봇의 앞·옆·회전 이동량을 구한다.</li>
<li>위치 적분은 <b>회전 중간각</b>(<code>yaw + dyaw/2</code>)으로 앞·옆 이동을 지도 좌표로 돌린다. 주기 시작 각을 쓰는 것보다 곡선 주행 오차가 작다.</li>
</ul>
<h4>핵심 3 — heading hold <code>Robot_HeadingHold</code></h4>
<ul>
<li>회전 명령이 0이고 이동 중일 때만 동작한다. 출발하거나 이동 방향이 바뀌는 순간의 yaw를 기준으로 잡고, 벗어난 만큼 회전 보정을 더한다.</li>
<li>엔코더 yaw(빠르지만 미끄러지면 틀림)와 IMU yaw(느리게 정확)를 같이 쓴다: 엔코더 오차에 P, "IMU가 엔코더보다 더 본 틀어짐"에 또 P, IMU 오차 적분에 I.</li>
<li>출력이 제한에 걸린 방향으로는 적분을 더 쌓지 않는다(anti-windup). 안 그러면 제한이 풀린 뒤 반대로 크게 넘어간다.</li>
<li>IMU가 끊겼다 돌아오면 IMU 기준만 다시 잡고 엔코더로 그 사이를 이어 간다.</li>
</ul>'''),
                    code('motor_control.c — 바퀴 하나의 PI 속도 제어', f'{FW}/Core/Src/motor_control.c', 'c', BY_SHARED, '''
<h4>무엇을 하나</h4>
<p>바퀴 하나(모터 + 엔코더 + MDD10A 채널)를 다룬다. 같은 코드를 바퀴 4개가 각자의 <code>Motor</code> 구조체로 쓴다.</p>
<h4>흐름 — <code>Motor_Update</code> (제어 주기마다)</h4>
<ol>
<li><b>엔코더 읽기</b>: 타이머 카운터 차이를 구한다. 16비트 타이머는 65535→0으로 넘어가므로 ±32768 범위로 펴 준다(wrap 처리).</li>
<li><b>속도 계산</b>: 최근 <code>speed_window</code>개 주기의 카운트를 합쳐 속도를 낸다. 한 주기만 쓰면 카운트가 적어 값이 출렁인다.</li>
<li><b>방향 전환</b>: MDD10A는 DIR 핀으로 방향을 바꾼다. 돌고 있는 중에 DIR을 바꾸면 충격이 크므로, 바퀴가 멈춘 것을 확인한 뒤(<code>stop_time_ms</code>) 바꾼다. 이미 멈춰 있던 바퀴는 기다리지 않고 바로 바꾼다.</li>
<li><b>가속 제한</b>: 목표 속도를 한 번에 주지 않고 <code>MOTOR_ACCELERATION_LIMIT_MM_S2</code>만큼씩 올린다.</li>
<li><b>출력 = 피드포워드 + P + I</b>: 피드포워드는 "이 속도면 대략 이 듀티"라는 기본값(정지 마찰 보상 + 속도 비례)이다. PI는 나머지 오차만 메운다.</li>
</ol>
<h4>배울 점</h4>
<ul>
<li>가속 중에는 양의 적분을 쌓지 않는다. 가속 제한 때문에 생기는 오차까지 적분하면 목표에 닿는 순간 과속한다.</li>
<li>출력이 0~100%를 벗어나는 방향의 적분은 저장하지 않는다(anti-windup).</li>
<li><code>isfinite()</code>로 NaN·무한대 명령을 걸러서 정지시킨다. 계산 오류가 모터 폭주로 이어지지 않게 하는 방어 코드다.</li>
</ul>'''),
                ],
            },
            {
                'id': 'MCU-2', 'title': '명령 수신과 telemetry (serial 통신)', 'status': 'ok', 'date': '2026-11-25',
                'summary': '''
<p>젯슨(ROS)과 STM32는 USB 가상 COM(USART2, 115200)으로 한 줄짜리 문자 명령을 주고받는다.</p>
<pre><code>젯슨 → STM32   V=&lt;mm/s&gt; VY=&lt;mm/s&gt; W=&lt;mrad/s&gt;
STM32 → 젯슨   L R X Y A T N H VY IS [QX QY QZ QW GX GY GZ QA GA]   (10 Hz)</code></pre>
<ul>
<li>0.5 s 동안 명령이 없으면 STM32가 스스로 정지한다(통신 끊김 대비).</li>
<li>범위를 벗어나거나 형식이 틀린 줄은 통째로 버린다. 일부 값만 적용하지 않는다.</li>
</ul>''',
                'issues': [
                    {'title': 'USB 케이블 불량으로 통신 끊김', 'status': 'fixed',
                     'symptom': '주행 중·정지 중 여러 번 serial이 끊겼다.',
                     'cause': '예전 USB 케이블.',
                     'fix': '케이블 교체 후 1000 mrad/s 회전에서도 끊김 없음, MCU 리셋 없음(<code>RCC_CSR</code> 0).'},
                ],
                'code': [
                    code('main.c — 메인 루프, 명령 해석, telemetry', f'{FW}/Core/Src/main.c', 'c', BY_CUBE, '''
<h4>무엇을 하나</h4>
<p>CubeMX가 만든 초기화 코드(<code>MX_*_Init</code>) 사이의 <code>USER CODE</code> 구역에 로봇 동작을 넣었다.
읽을 때는 <code>UART_ReceiveTask</code>, <code>UART_ApplyCommand</code>, <code>Telemetry_Format</code>, <code>main</code>의 <code>while (1)</code>만 보면 된다.</p>
<h4>메인 루프 순서</h4>
<ol>
<li><code>UART_ReceiveTask</code>: 인터럽트가 링 버퍼에 쌓은 바이트를 꺼내 한 줄(<code>\\n</code>)을 완성한다.</li>
<li><code>UART_ApplyCommand</code>: <code>V= VY= W=</code>를 <code>strtol</code>로 읽고, 세 값이 모두 정상일 때만 한꺼번에 적용한다.</li>
<li>명령 타임아웃(<code>COMMAND_TIMEOUT_MS</code>)이 지나면 속도를 0으로 만든다.</li>
<li><code>ImuApp_Process</code>: IMU 읽기. 재연결은 수백 ms를 기다리므로 정지 상태에서만 허용한다.</li>
<li>제어 주기마다: 피드포워드 설정 → heading hold → 역기구학 → 바퀴 제어·위치 적분.</li>
<li>100 ms마다 telemetry 한 줄을 인터럽트 송신(<code>HAL_UART_Transmit_IT</code>)으로 보낸다. 송신을 기다리지 않아 제어가 멈추지 않는다.</li>
</ol>
<h4>배울 점</h4>
<ul>
<li>수신은 인터럽트(빠르게 버퍼에만 넣기)와 메인 루프(해석)로 나눴다. 인터럽트 안에서 문자열을 해석하면 다른 인터럽트가 밀린다.</li>
<li>버퍼가 넘치면 그 줄을 끝까지 버린다(<code>uart_discard_line</code>). 잘린 명령이 엉뚱한 속도로 해석되는 것을 막는다.</li>
<li>시간 비교는 <code>(uint32_t)(now - last) &gt;= period</code> 꼴로 쓴다. <code>HAL_GetTick()</code>이 49일 뒤 0으로 넘어가도 맞게 동작한다.</li>
<li>telemetry의 <code>L</code>/<code>R</code>은 같은 쪽 앞뒤 바퀴의 평균이다. 예전 2륜 ROS 브리지와 형식을 맞추려고 남겼고, 옆 이동 속도는 <code>VY</code>로 따로 보낸다.</li>
</ul>'''),
                ],
            },
            {
                'id': 'MCU-3', 'title': '엔코더 풀업과 방향 점검', 'status': 'ok', 'date': '2026-12-07',
                'summary': '''
<p>자작 HAT를 단 뒤, 엔코더 입력 8핀을 STM32 내부 풀업으로 바꾸고 바퀴마다 손으로 돌려 방향을 확인했다.</p>
<ul>
<li>풀업 전: 아무것도 안 꽂아도 바퀴당 약 24 mm/s가 잡혔다(60 Hz 전원 잡음).</li>
<li>풀업 후: 0 mm/s. 플래시 후 확인 완료.</li>
<li>손 돌리기 점검 도구 <code>enc_check.py</code>로 4바퀴 방향 확인.</li>
</ul>''',
                'issues': [
                    {'title': '떠 있는 입력이 잡음을 받음', 'status': 'fixed',
                     'symptom': '엔코더를 안 꽂았는데 속도가 약 24 mm/s로 나오고, 핀을 손으로 만지면 더 커졌다.',
                     'cause': '입력 핀이 어디에도 연결되지 않은 "떠 있는" 상태라 주변 60 Hz 전원 잡음이 그대로 들어왔다. 엔코더 카운터는 A/B 4개 모서리를 다 세므로 60 Hz × 4 = 초당 240 카운트 ≈ 24 mm/s.',
                     'fix': '<code>stm32f4xx_hal_msp.c</code>의 엔코더 핀 설정을 <code>GPIO_NOPULL</code> → <code>GPIO_PULLUP</code>으로 바꾸고, <code>.ioc</code>에도 같게 적어 CubeMX 재생성 때 지워지지 않게 했다.'},
                    {'title': '왼쪽 엔코더 두 개 방향 반대', 'status': 'fixed',
                     'symptom': '왼쪽 바퀴를 앞으로 돌렸는데 속도가 음수로 나왔다.',
                     'cause': 'HAT 배선에서 왼쪽 엔코더 A/B 선이 바뀜.',
                     'fix': '사용자가 A/B 선을 바꿔 연결.'},
                    {'title': 'FR 바퀴 폭주(−350 mm/s)', 'status': 'fixed',
                     'symptom': '주행 시험 중 FR이 반대 방향으로 빠르게 돌았다.',
                     'cause': 'FR 커넥터를 반대로 꽂음. 엔코더 부호가 반대가 되면 PI 제어가 오차를 키우는 쪽으로 출력을 올린다(양의 되먹임).',
                     'fix': '커넥터를 바로 꽂음. 이후 시험 스크립트의 정지 기준을 150 → 부호 검사 + 200 mm/s로 강화.'},
                    {'title': '바퀴를 옮겨 돌릴 때 "판단 불가" 표시', 'status': 'fixed',
                     'symptom': '바퀴를 바꿔 돌리는 순간 <code>여러 바퀴 / 판단 불가</code>가 잠깐 뜬다.',
                     'cause': '속도가 평균 창으로 계산돼서 앞 바퀴 속도가 남아 있는 동안 두 바퀴가 같이 보인다. 정상 동작.',
                     'fix': '한 바퀴씩 돌리고 1초 정도 기다린 값을 본다.'},
                ],
                'code': [
                    code('enc_check.py — 손 돌리기 점검', f'{WS}/tools/enc_check.py', 'python', BY_CLAUDE, '''
<h4>무엇을 하나</h4>
<p>STM32 telemetry를 읽고 <code>L</code>, <code>R</code>, <code>VY</code> 세 값의 부호 조합으로 "지금 어느 바퀴가 어느 방향으로 도는지"를 추정해 보여 준다.</p>
<h4>원리</h4>
<p>바퀴 하나만 돌리면 기구학 식에서 그 바퀴 항만 남는다. 예를 들어 FL만 앞으로 돌면
<code>L = (FL + RL)/2 &gt; 0</code>, <code>R = 0</code>, <code>VY ∝ −FL &lt; 0</code>. 그래서 부호 3개 조합이 바퀴마다 다르다.</p>
<pre><code class="language-python">GUESS = {(1, 0, -1): 'FL 앞으로', (1, 0, 1): 'RL 앞으로',
         (0, 1, 1): 'FR 앞으로', (0, 1, -1): 'RR 앞으로', ...}</code></pre>
<h4>배울 점</h4>
<ul>
<li><code>TH = 3</code> mm/s 아래는 0으로 본다. 잡음 때문에 부호가 깜빡이는 것을 막는 문턱값이다.</li>
<li>모르는 키나 숫자가 아닌 값은 <code>try/except</code>로 건너뛴다. telemetry 필드가 늘어나도 도구가 깨지지 않는다.</li>
</ul>'''),
                    code('stm32f4xx_hal_msp.c — 엔코더 핀 풀업', f'{FW}/Core/Src/stm32f4xx_hal_msp.c', 'c', BY_CUBE, '''
<h4>무엇을 하나</h4>
<p>CubeMX가 만드는 주변장치 핀 설정 파일이다. 타이머 1~4의 엔코더 모드 핀 설정에서 한 줄씩만 바꿨다.</p>
<pre><code class="language-c">GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
GPIO_InitStruct.Pull = GPIO_PULLUP;      // 바꾼 줄 (이전 GPIO_NOPULL)
GPIO_InitStruct.Alternate = GPIO_AF1_TIM1;</code></pre>
<h4>풀업이 무엇인가</h4>
<ul>
<li>핀과 3.3 V 사이에 약 40 kΩ 저항을 칩 안에서 연결한다. 아무것도 안 꽂히면 핀이 High로 고정되어 잡음에 흔들리지 않는다.</li>
<li>JGB37-520 엔코더(홀 센서, 오픈 컬렉터 계열)는 신호를 Low로 당기는 방식이라 풀업이 있어야 High가 제대로 나온다.</li>
<li>내부 풀업은 약하다(40 kΩ). 선이 길거나 잡음이 크면 외부 저항(4.7–10 kΩ)이 더 확실하다.</li>
</ul>
<p>참고: 타이머 입력 필터(<code>IC1Filter = 4</code>)도 짧은 잡음 펄스를 걸러 준다.</p>'''),
                ],
            },
            {
                'id': 'MCU-4', 'title': '주행 시험 (십자·사각·원·대각선)', 'status': 'warn', 'date': '2026-12-08',
                'summary': '''
<p>바닥에서 여러 경로를 달리며 엔코더 기록을 남겼다. 회전·십자·사각·원은 정상, 대각선에서 FL·RR 미끄러짐이 남아 있다.</p>
<ul>
<li><code>mecanum_log_test.py</code>: 원·사각·십자·회전 시험 + SWD로 엔코더 레지스터를 직접 읽어 CSV 기록.</li>
<li><code>diag.py</code>: 대각선 4방향, 각 3초. 부호 이상이나 200 mm/s 초과 시 바로 정지.</li>
</ul>''',
                'issues': [
                    {'title': '대각선에서 FL·RR 미끄러짐', 'status': 'open',
                     'symptom': '앞-오른쪽/뒤-왼쪽 대각선에서 도는 두 바퀴(FL, RR)가 눈에 띄게 미끄러진다.',
                     'cause': '추정: 대각선 주행은 바퀴 2개만 구동한다. 4륜 강체 차체는 바닥이 조금만 고르지 않아도 한 대각선 쌍에 하중이 덜 실려서 그 쌍이 미끄러진다. 배터리 위치도 영향.',
                     'fix': '실측 게이트에서 모서리 누르기·종이 당기기로 바퀴별 접촉 확인, 필요하면 심(shim)으로 높이 보정.'},
                    {'title': '안전 정지 기준이 너무 느슨했음', 'status': 'fixed',
                     'symptom': 'FR 폭주 때 스크립트가 바로 멈추지 않았다.',
                     'cause': '정지 기준이 "속도 150 mm/s 초과"뿐이었다. 방향이 반대인 것은 검사하지 않았다.',
                     'fix': '명령과 부호가 반대(−20 이하)이거나 200 mm/s를 넘으면 정지하도록 바꿨다. 출발 직후 0.8초는 가속 구간이라 검사하지 않는다.'},
                ],
                'code': [
                    code('diag.py — 대각선 시험', f'{WS}/tools/diag.py', 'python', BY_CLAUDE, '''
<h4>무엇을 하나</h4>
<p>대각선 4방향(앞-왼, 뒤-오른, 앞-오른, 뒤-왼)을 각 3초 달리고, 각 구간의 이동 거리·진행각·끝 방향을 출력한다.</p>
<h4>구조</h4>
<ul>
<li><code>poll()</code>: serial에서 받은 바이트를 줄 단위로 잘라 최신 telemetry를 <code>st</code> 딕셔너리에 갱신한다. 줄이 덜 왔으면 <code>buf</code>에 남겨 둔다.</li>
<li><code>hold(v, vy, sec)</code>: 0.1초마다 같은 명령을 다시 보낸다. STM32는 0.5초 동안 명령이 없으면 멈추므로 계속 보내야 한다.</li>
<li><code>loc()</code>: 시작 위치·방향 기준으로 좌표를 돌려서 "로봇 처음 방향 기준" 이동을 계산한다.</li>
<li><code>finally</code>에서 정지 명령을 5번 보낸다. Ctrl+C나 오류로 끝나도 로봇이 멈춘다.</li>
</ul>
<h4>주의</h4>
<p>출력은 엔코더 기준이라 바퀴가 미끄러진 만큼은 보이지 않는다. 미끄러짐은 눈이나 LiDAR·IMU로 따로 봐야 한다.</p>'''),
                    code('mecanum_log_test.py — 경로 주행 + SWD 기록', f'{WS}/tools/mecanum_log_test.py', 'python', BY_CLAUDE, '''
<h4>무엇을 하나</h4>
<p>원·사각·십자·회전 경로를 명령하면서 50 ms마다 명령값, 바퀴 4개 엔코더 카운트, telemetry를 CSV(<code>tools/logs/</code>)로 남긴다.</p>
<h4>특징</h4>
<ul>
<li><b>SWD로 엔코더 읽기</b>: openocd를 띄우고 TCL 포트(6666)로 타이머 <code>CNT</code> 레지스터 주소를 직접 읽는다. MCU를 멈추지 않고 읽으므로 펌웨어를 바꾸지 않고도 바퀴별 원시 카운트를 얻는다.</li>
<li>회전 시험은 시간 기준(<code>rotate</code>)과 엔코더 각도 기준(<code>spin</code>) 두 가지. <code>spin</code>은 멈춘 뒤 관성으로 더 도는 양을 <code>SPIN_OVERSHOOT_RAD_PER_RAD_S</code>로 미리 빼고 멈춘다.</li>
<li>ST-LINK를 쓰므로 노트북에서만, CubeIDE 디버그와 동시에 실행할 수 없다.</li>
</ul>'''),
                ],
            },
        ],
    },
    # ------------------------------------------------------------------ IMU
    {
        'id': 'IMU', 'title': 'IMU', 'sub': 'BNO085 자세 센서',
        'desc': 'BNO085를 I2C로 읽어 yaw와 각속도를 얻는다. 자기장 센서를 쓰지 않는 Game Rotation Vector를 써서 모터 자기장 영향을 피한다.',
        'stages': [
            {
                'id': 'IMU-1', 'title': 'BNO085 연결과 yaw 보정', 'status': 'ok', 'date': '2026-12-08',
                'summary': '''
<p>BNO085를 I2C(100 kHz)로 연결하고 Game Rotation Vector와 보정 자이로를 50 Hz로 받는다. telemetry에 <code>IS=1</code>과 쿼터니언·자이로를 붙여 보낸다.</p>
<ul>
<li>yaw 변화량에 <code>IMU_YAW_SCALE</code> 1.0053을 곱한다(이전 차체에서 바닥 테이프로 실측, IMU가 회전을 0.5% 작게 잼).</li>
<li>센서가 스스로 리셋되면 yaw가 0°부터 다시 시작하는데, 직전 yaw에서 이어 붙이도록 처리했다.</li>
</ul>''',
                'issues': [
                    {'title': '젯슨에서 IS=0 (IMU 안 잡힘)', 'status': 'fixed',
                     'symptom': '젯슨에 연결하자 telemetry가 계속 <code>IS=0</code>.',
                     'cause': 'IMU SCL 선이 잘려 있었다.',
                     'fix': '사용자가 선을 수리한 뒤 <code>IS=1</code> 확인.'},
                    {'title': '회전 중 yaw가 108° → 0°로 튐', 'status': 'fixed',
                     'symptom': '제자리 회전 중 yaw가 갑자기 0°가 됐다(2026-11-24).',
                     'cause': 'RST 선 접촉 불량으로 센서가 리셋되어 Game Rotation Vector가 0°부터 다시 시작.',
                     'fix': '리셋 이벤트를 받으면 직전 yaw에서 이어 가고, 끊긴 시간 동안의 회전은 마지막 각속도로 메우도록 펌웨어 수정.'},
                ],
                'code': [
                    code('imu_app.c — BNO085 연결 계층', f'{FW}/Core/Src/imu_app.c', 'c', BY_CLAUDE, '''
<h4>무엇을 하나</h4>
<p>CEVA SH-2 라이브러리(BNO085 제조사 드라이버)에 I2C 읽기·쓰기 함수(<code>hal_read</code>, <code>hal_write</code>)를 연결하고, 받은 센서 값을 <code>g_imu</code>에 정리한다.</p>
<h4>핵심 — <code>sensor_callback</code></h4>
<ul>
<li>쿼터니언에서 yaw를 구한다: <code>atan2(2(wz + xy), 1 − 2(y² + z²))</code>.</li>
<li>yaw를 그대로 쓰지 않고 <b>변화량</b>에 배율을 곱해 누적한다. 배율 보정은 절대값이 아니라 회전량에 걸어야 하기 때문이다.</li>
<li>보정한 yaw를 쿼터니언에 다시 반영할 때는 Z축 회전 쿼터니언을 앞에서 곱한다. roll·pitch는 건드리지 않는다.</li>
</ul>
<h4>연결 관리</h4>
<ul>
<li><code>ImuApp_Process</code>는 INT 핀이 Low일 때만 실제 I2C를 읽는다(센서가 "데이터 있음"을 알려 줄 때).</li>
<li>1초 동안 데이터가 없으면 끊김으로 보고, 3초마다 재연결을 시도한다. 재연결은 정지 중에만 한다.</li>
<li><code>ImuApp_IsFresh</code>: 회전·자이로 둘 다 최근 값이 있을 때만 유효로 본다. heading hold와 telemetry <code>IS</code>가 이 값을 쓴다.</li>
</ul>'''),
                ],
            },
            {
                'id': 'IMU-2', 'title': 'IMU 기준 정밀 회전', 'status': 'ok', 'date': '2026-12-08',
                'summary': '''
<p>엔코더 각도로 멈추는 회전은 관성 때문에 2.9~8.7° 더 돌았다. IMU yaw를 보면서 목표 20° 앞에서 감속(500 → 150 mrad/s)하니 최종 오차 약 −0.2°.</p>
<ul>
<li>같은 시험에서 IMU와 엔코더 회전량 비율 1.0027 → 회전 반경 k 175.95가 맞다는 근거.</li>
</ul>''',
                'issues': [
                    {'title': '회전 후 관성으로 더 돎', 'status': 'fixed',
                     'symptom': '360° 회전이 매번 다르게 넘어갔다(−4.6°, −1.7° 등).',
                     'cause': '멈춘 뒤 미끄러지는 양이 매번 달라서, 고정 상수(<code>SPIN_OVERSHOOT</code> 0.26 → 0.05 → 0.10)로는 맞출 수 없었다.',
                     'fix': '상수 대신 목표 근처에서 감속하는 방식(<code>spin_imu.py</code>)으로 해결.'},
                    {'title': '잘못된 판단: "엔코더가 회전을 1.8% 적게 잰다"', 'status': 'fixed',
                     'symptom': '눈으로 본 회전량만으로 k를 173으로 바꿔야 한다고 판단했다.',
                     'cause': '측정 근거 없이 눈대중으로 결론을 냄.',
                     'fix': 'IMU 비교 시험 결과 차이는 0.27%뿐이어서 판단을 철회하고 k를 유지. 교훈: 보정값은 계측으로만 바꾼다.'},
                ],
                'code': [
                    code('spin_imu.py — IMU 기준 회전', f'{WS}/tools/spin_imu.py', 'python', BY_CLAUDE, '''
<h4>무엇을 하나</h4>
<p>반시계 360° 후 시계 360°를 돌고, IMU와 엔코더가 각각 몇 도로 쟀는지 출력한다.</p>
<h4>핵심</h4>
<ul>
<li><b>yaw 펼치기(unwrap)</b>: 쿼터니언 yaw는 −180~180°라 한 바퀴를 넘으면 튄다. 이전 값과의 차이를 −π~π로 접어서 누적하면 360°도 연속으로 셀 수 있다.
<pre><code class="language-python">st['un'] += (y - st['prev'] + math.pi) % (2 * math.pi) - math.pi</code></pre></li>
<li><b>2단 속도</b>: 남은 각도가 20°보다 크면 500 mrad/s, 작으면 150 mrad/s. 0.5° 남으면 정지.</li>
<li><b>안전 검사</b>: 왼쪽·오른쪽 바퀴 부호가 회전 방향과 반대거나 150 mm/s를 넘으면 정지, IMU가 끊기면 정지, 30초 넘으면 정지.</li>
</ul>
<p>쿼터니언 yaw를 <code>2·atan2(qz, qw)</code>로 간단히 구한 것은 로봇이 거의 수평이라 roll·pitch가 0에 가깝기 때문이다.</p>'''),
                ],
            },
        ],
    },
    # ------------------------------------------------------------------ SCAN
    {
        'id': 'SCAN', 'title': 'SCAN', 'sub': 'C1 LiDAR',
        'desc': 'Slamtec C1 LiDAR로 주변 거리를 360° 읽는다. 차체 뒤를 향해 장착되어 있다.',
        'stages': [
            {
                'id': 'SCAN-1', 'title': 'LiDAR 연결과 RViz 확인', 'status': 'ok', 'date': '2026-12-08',
                'summary': '''
<p>젯슨에서 <code>sllidar_ros2</code>로 <code>/scan</code>을 내고, 노트북 RViz로 본다. USB 장치 이름은 udev 규칙으로 <code>/dev/lidar</code>, <code>/dev/stm32</code>에 고정했다.</p>''',
                'issues': [],
                'code': [
                    code('99-robot-usb.rules — USB 장치 이름 고정', f'{WS}/tools/jetson/99-robot-usb.rules', 'ini', BY_CLAUDE, '''
<h4>무엇을 하나</h4>
<p>USB 장치는 꽂는 순서에 따라 <code>/dev/ttyACM0</code>, <code>/dev/ttyUSB0</code> 등 이름이 바뀐다. udev 규칙으로 제조사·제품 ID를 보고 항상 같은 별명을 붙인다.</p>
<ul>
<li>STM32 ST-LINK 가상 COM: <code>0483:374b</code> → <code>/dev/stm32</code></li>
<li>C1 LiDAR(CP210x USB-UART): <code>10c4:ea60</code> → <code>/dev/lidar</code></li>
</ul>
<p>ID는 <code>lsusb</code>로 확인한다. 설치 명령은 파일 첫 줄 주석에 있다.</p>'''),
                    code('slam.rviz — RViz 화면 설정 (시험용)', f'{TEST}/slam.rviz', 'yaml', BY_CLAUDE, '''
<p>고정 프레임 <code>map</code>, 표시 항목 Grid · Map(<code>/map</code>, transient local) · TF · LaserScan(best effort).
<code>/scan</code>은 센서 데이터라 best effort QoS로 받아야 화면에 나온다. <code>/map</code>은 늦게 켠 RViz도 마지막 지도를 받도록 transient local로 받는다.</p>'''),
                ],
            },
            {
                'id': 'SCAN-2', 'title': '장착 방향 측정', 'status': 'ok', 'date': '2026-12-08',
                'summary': '''
<p>로봇을 0.24 m 앞으로 움직이기 전후 스캔을 겹쳐 맞춰 보니, 로봇 앞 방향이 LiDAR 기준 178°였다(일치율 95%). 그래서 <code>base_link → laser</code> yaw는 180°(π)로 둔다.</p>
<p>이 측정은 그때그때 계산으로 했고 별도 스크립트로 남기지 않았다. 위치(xyz)는 아직 임시값이라 실측 게이트에서 잰다.</p>''',
                'issues': [
                    {'title': 'scipy가 numpy 2.2와 호환되지 않음', 'status': 'fixed',
                     'symptom': '스캔 매칭에 <code>scipy.spatial.cKDTree</code>를 쓰려니 import 오류.',
                     'cause': '설치된 scipy가 numpy 2.2.6과 맞지 않음.',
                     'fix': 'numpy만으로 격자 지도를 만들어 겹침을 세는 방식으로 대신했다.'},
                ],
                'code': [],
            },
        ],
    },
    # ------------------------------------------------------------------ ROS
    {
        'id': 'ROS', 'title': 'ROS', 'sub': 'ROS 2 Humble · 통신 · SLAM · 탐사',
        'desc': '젯슨이 LiDAR·모터 브리지를 돌리고, 노트북이 SLAM과 RViz를 돌린다(UPS 감시 연결 전까지). 아래 SLAM·탐사는 시험 단계이며 정식 bringup에는 아직 넣지 않았다.',
        'stages': [
            {
                'id': 'ROS-1', 'title': '젯슨 ↔ 노트북 통신 (DDS)', 'status': 'warn', 'date': '2026-12-08',
                'summary': '''
<p>같은 <code>ROS_DOMAIN_ID=20</code>을 써도 아이폰 핫스팟에서는 서로를 찾지 못했다. Fast DDS에 상대 IP를 직접 적어 주는 설정으로 해결했다. 아직 시험용 설정이다.</p>''',
                'issues': [
                    {'title': '핫스팟에서 노드끼리 못 찾음', 'status': 'fixed',
                     'symptom': '<code>ros2 topic list</code>에 상대 쪽 토픽이 안 보임.',
                     'cause': 'DDS는 기본적으로 멀티캐스트로 상대를 찾는데, 핫스팟이 멀티캐스트를 막거나 버린다.',
                     'fix': '<code>fastdds_peers.xml</code>에 두 기기 IP를 적고 <code>FASTRTPS_DEFAULT_PROFILES_FILE</code>로 지정(양쪽 모두).'},
                    {'title': 'ssh를 끊으면 노드가 같이 죽음', 'status': 'fixed',
                     'symptom': '원격으로 띄운 LiDAR 노드가 ssh 세션이 끝나자 꺼졌다.',
                     'cause': '세션이 끝날 때 그 세션의 프로세스에 종료 신호(SIGHUP)가 간다.',
                     'fix': '<code>setsid nohup ... &lt; /dev/null &amp;</code>로 새 세션에서 띄우고 입력도 끊는다.'},
                    {'title': 'pgrep/pkill이 자기 자신을 잡음', 'status': 'fixed',
                     'symptom': '"이미 실행 중"으로 잘못 판단해 노드를 안 띄우거나, pkill이 명령을 보낸 셸을 죽였다(종료 코드 144).',
                     'cause': '<code>pgrep -f 패턴</code>은 명령줄 전체를 검색하므로, 그 패턴이 들어 있는 ssh 명령 자체도 걸린다.',
                     'fix': '<code>pgrep -x sllidar_node</code>처럼 정확한 이름을 쓰거나, <code>[s]llidar</code>처럼 대괄호 패턴을 써서 자기 명령줄과 겹치지 않게 했다.'},
                    {'title': '와이파이가 바뀌면 연결 끊김', 'status': 'open',
                     'symptom': '노트북이 집 와이파이로 넘어가자 젯슨(핫스팟)에 접속 불가.',
                     'cause': '두 기기가 다른 네트워크에 있음. peers XML의 IP도 핫스팟 기준.',
                     'fix': '젯슨 네트워크를 어떻게 고정할지 결정 필요(정식 단계 R2).'},
                ],
                'code': [
                    code('fastdds_peers.xml — 상대 IP 직접 지정 (시험용)', f'{TEST}/fastdds_peers.xml', 'xml', BY_CLAUDE, '''
<p><code>initialPeersList</code>에 젯슨(172.20.10.2)과 노트북(172.20.10.5)을 적는다. 멀티캐스트 없이도 이 주소로 직접 상대를 찾는다.
양쪽 모두 <code>export FASTRTPS_DEFAULT_PROFILES_FILE=/경로/fastdds_peers.xml</code>을 한 뒤 노드를 띄워야 한다. 네트워크가 바뀌면 IP를 고쳐야 한다.</p>'''),
                    code('start_jetson.sh — 젯슨 시험 노드 실행 (시험용)', f'{TEST}/start_jetson.sh', 'bash', BY_CLAUDE, '''
<p>젯슨에서 세 노드를 백그라운드로 띄운다.</p>
<ol>
<li><code>sllidar_c1_launch.py</code> — <code>/scan</code></li>
<li><code>motor_bridge cmd_vel_receiver</code> — <code>/cmd_vel</code>을 받아 STM32로, telemetry를 <code>/odom</code>·TF로</li>
<li><code>static_transform_publisher</code> — <code>base_link → laser</code> (x 0.05, z 0.15, yaw π). 위치는 임시값.</li>
</ol>
<p>정식 bringup(<code>robot_description</code>)과 분리한 시험 스크립트다. 지금 브리지는 예전 코드라 <code>VY</code>를 보내지 못한다.</p>'''),
                ],
            },
            {
                'id': 'ROS-2', 'title': 'SLAM 지도 만들기 (시험)', 'status': 'test', 'date': '2026-12-08',
                'summary': '''
<p>젯슨의 <code>/scan</code>·<code>/odom</code>을 노트북의 <code>slam_toolbox</code>(online async)가 받아 지도를 만든다. 지도 생성과 저장까지 확인했다.</p>''',
                'issues': [
                    {'title': '노트북 SLAM이 스캔을 못 받음', 'status': 'fixed',
                     'symptom': 'SLAM 노드가 떠 있는데 지도가 안 생김.',
                     'cause': '와이파이 연결이 불안정해 스캔이 끊김.',
                     'fix': '연결이 좋아진 뒤(ping 약 16 ms) 정상 동작. 근본 해결은 R2.'},
                ],
                'code': [
                    code('slam_test.yaml — slam_toolbox 설정 (시험용 사본)', f'{TEST}/slam_test.yaml', 'yaml', BY_CLAUDE, '''
<p>정식 설정 <code>robot_description/config/slam_toolbox.yaml</code>의 사본이다. 이 로봇에 맞춰 바꾼 값:</p>
<ul>
<li><code>base_frame: base_link</code> — URDF에 <code>base_footprint</code>가 없음.</li>
<li><code>max_laser_range</code> 12 m — C1 사양.</li>
<li><code>minimum_travel_distance</code> 0.2 m / <code>minimum_travel_heading</code> 0.3 rad — 느린 로봇이라 이만큼 움직일 때마다 스캔을 지도에 넣는다.</li>
</ul>'''),
                ],
            },
            {
                'id': 'ROS-3', 'title': '반응형 장애물 회피 주행 (시험)', 'status': 'test', 'date': '2026-12-08',
                'summary': '''
<p>지도 없이 LiDAR만 보고 앞이 막히면 더 열린 쪽으로 돌아 피하는 단순 주행. SLAM 지도를 채우는 용도로 썼다.</p>
<ul><li>정지 0.50 m, 다시 출발 0.70 m. 막히면 6초 뒤 반대로, 14초 뒤 후진.</li></ul>''',
                'issues': [
                    {'title': '좁은 곳에서 갇힘', 'status': 'fixed',
                     'symptom': '구석에서 좌우로 계속 돌기만 했다.',
                     'cause': '회전 방향을 매번 "더 열린 쪽"으로 다시 골라서 두 방향 사이를 왕복.',
                     'fix': '회전 방향을 한 번 정하면 유지하고, 6초 막히면 반대로, 14초면 후진 후 다시 시도하도록 상태를 추가.'},
                    {'title': '목표 없이 돌아다님', 'status': 'fixed',
                     'symptom': '이미 본 곳을 계속 다시 감.',
                     'cause': '지도를 보지 않는 반응형 방식의 한계.',
                     'fix': '지도에서 안 가 본 곳을 고르는 frontier 탐사(ROS-4)로 넘어감.'},
                ],
                'code': [
                    code('explore.py — 반응형 회피', f'{TEST}/explore.py', 'python', BY_CLAUDE, '''
<h4>구조</h4>
<ul>
<li><code>cb</code>: 스캔을 받을 때마다 각도를 로봇 기준으로 바꾼다. LiDAR가 뒤를 보고 있으므로 +180°를 더해 −180~180°로 접는다. 0.12 m 이하(차체에 맞은 점)와 무한대는 버린다.</li>
<li><code>sec(lo, hi)</code>: 각도 구간 안의 최소(또는 평균) 거리. 앞(±35°), 넓은 앞(±60°), 좌·우, 뒤 구간을 본다.</li>
<li><code>decide</code>: 상태 기계. <code>FWD</code>(전진, 좌우 거리 차로 살짝 조향) ↔ <code>TURN</code>(제자리 회전).</li>
<li><code>tick</code>: 0.1초마다 명령을 내보낸다. 스캔이 0.5초 넘게 안 오면 0을 보낸다.</li>
</ul>
<h4>배울 점</h4>
<ul>
<li>정지 거리(0.50)와 출발 거리(0.70)를 다르게 둔 것은 히스테리시스다. 같으면 경계에서 멈춤·출발을 반복한다.</li>
<li>센서가 끊기면 멈추는 감시(<code>s.last</code>)는 실제 로봇 코드에 꼭 필요하다.</li>
</ul>'''),
                ],
            },
            {
                'id': 'ROS-4', 'title': 'Frontier 탐사 (시험)', 'status': 'test', 'date': '2026-12-08',
                'summary': '''
<p>SLAM 지도에서 "가 본 곳과 안 가 본 곳의 경계(frontier)" 중 가장 가까운 곳을 골라 경로를 만들고 따라간다. 남은 경계가 없으면 탐사 완료.</p>
<p>Nav2를 쓰지 않은 시험 구현이다. 정식으로는 Nav2(S2) 위에 다시 만든다.</p>''',
                'issues': [
                    {'title': '지도에 벽이 두 줄로 생김', 'status': 'open',
                     'symptom': '오른쪽 가운데 세로 벽이 이중선으로 그려졌다.',
                     'cause': '미확인. 회전 중 위치 추정 오차 또는 LiDAR 위치 임시값 영향 추정.',
                     'fix': '실측 게이트(LiDAR 위치) 후 다시 확인.'},
                    {'title': '아래쪽 열린 곳에서 반복해서 막힘 (0.27–0.29 m)', 'status': 'open',
                     'symptom': '지도상 열려 있는 아래쪽으로 가다가 앞 0.27–0.29 m에서 계속 멈춤.',
                     'cause': '미확인. 실제로 무엇이 있는지 확인 필요(LiDAR 평면보다 낮거나 높은 물체일 가능성).',
                     'fix': '현장 확인 대기.'},
                ],
                'code': [
                    code('frontier.py — frontier 탐사', f'{TEST}/frontier.py', 'python', BY_CLAUDE, '''
<h4>계획 <code>plan</code></h4>
<ol>
<li><b>지도 분류</b>: <code>OccupancyGrid</code> 값 −1 = 미지, 65 이상 = 벽, 25 미만 = 빈 곳.</li>
<li><b>벽 부풀리기</b>: 로봇 반경 0.20 m만큼 벽을 두껍게 만든다. 그러면 로봇을 점으로 보고 경로를 찾아도 벽에 부딪히지 않는다.</li>
<li><b>frontier 찾기</b>: 지나갈 수 있는 칸 중 상하좌우에 미지 칸이 붙은 곳.</li>
<li><b>BFS</b>: 로봇 위치에서 넓이 우선 탐색으로 퍼져 나가다가 처음 만나는 frontier가 가장 가까운 목표. 0.3 m 이상 떨어져 있고, 주변 5×5에 frontier가 3칸 이상(잡음 한 칸이 아님)이어야 한다.</li>
<li><b>경로</b>: BFS 부모를 거슬러 올라가 경로를 만들고 0.2 m 간격 경유점으로 줄인다.</li>
</ol>
<h4>제어 <code>tick</code></h4>
<ul>
<li>위치는 TF <code>map → base_link</code>에서 얻는다(SLAM이 보정한 위치).</li>
<li>0.3 m 앞 경유점을 향해, 방향 오차가 0.5 rad보다 크면 제자리 회전, 아니면 전진하며 조향(<code>w = 1.2·e</code>).</li>
<li>앞 ±35°에 0.30 m 이내 장애물이 있거나 8초 동안 진척이 없으면 그 목표를 금지 목록에 넣고 다시 계획한다.</li>
<li>4초마다 다시 계획해서 지도가 바뀐 것을 반영한다.</li>
</ul>'''),
                ],
            },
            {
                'id': 'ROS-5', 'title': 'URDF · 브리지 · EKF 정식 반영', 'status': 'ok', 'date': '2026-12-14',
                'summary': '''
<p>시험용으로 쓰던 값을 정식 작업 공간(<code>robot_description</code>, <code>motor_bridge</code>)에 반영하고 젯슨에 배포했다.</p>
<ul>
<li><b>URDF</b>: 차체 상자 228 × 148 × 95 mm(바닥 + 17 mm부터), LiDAR 받침 94 × 78 × 42 mm, LiDAR 스캔면 z +143.8 mm·yaw 180°,
IMU 칩 중심 (48.75, −0.5, −4) mm. 모두 사용자 실측(2026-12-11).</li>
<li><b>브리지</b>: <code>/cmd_vel</code>의 옆 속도(<code>linear.y</code>)를 STM32로 보냄(<code>V= VY= W=</code>), <code>/odom</code>에 옆 속도 발행,
<code>wheel_track_m</code> 0.2431(구 2륜) → 0.3519(= 좌우 217.4 + 앞뒤 134.5 mm, 펌웨어 k 175.95 × 2).</li>
<li><b>EKF</b>: <code>use_ekf:=true</code>면 EKF가 odom TF를 내고 브리지는 TF를 끈다. 방향은 IMU, 거리는 엔코더.</li>
<li>확인: 젯슨에서 <code>wheel_track_m</code> 0.3519, TF <code>base_link→laser</code> (0.067, 0, 0.144) yaw 180°.</li>
</ul>
<h4>주행 실측 (2026-12-10, 500 mm × 5회씩)</h4>
<table><tr><th>방향</th><th>실측 / 엔코더</th></tr>
<tr><td>앞</td><td>0.9998</td></tr><tr><td>뒤</td><td>0.9941</td></tr>
<tr><td>왼쪽</td><td>0.983</td></tr><tr><td>오른쪽</td><td>0.962</td></tr>
<tr><td>회전 360° (IMU 대비)</td><td>엔코더가 약 0.85 % 작게 잼</td></tr></table>
<p>앞뒤는 보정 불필요. 옆 이동 오차는 롤러 미끄러짐이라 SLAM이 보정하므로 지금은 보정하지 않음.</p>''',
                'issues': [
                    {'title': '<code>wheel_track_m</code>이 구 2륜 값', 'status': 'fixed',
                     'symptom': '<code>/odom</code> 회전 속도가 실제의 약 1.45배.',
                     'cause': '펌웨어는 메카넘 값(k 175.95)으로 바뀌었는데 브리지 파라미터만 예전 값(0.2431)으로 남아 있었음. 위치·방향은 STM32 값을 그대로 써서 정상이었음.',
                     'fix': '0.3519로 수정. 펌웨어 telemetry 주석의 계약(<code>WHEEL_TRACK_MM + WHEEL_BASE_MM</code>)과 일치.'},
                ],
                'code': [
                    code('robot.urdf — 메카넘 차체', f'{WS}/src/robot_description/urdf/robot.urdf', 'xml', BY_CLAUDE, '''
<p><code>base_link</code> = 바퀴 4개 중심, 높이는 바퀴 축(바닥 + 40 mm). 모든 위치는 판 앞 끝(x +121.75 mm)과 왼쪽 끝(y +74 mm)에서 실측값을 빼서 계산했다.
LiDAR를 뒤로 달았기 때문에 <code>laser_joint</code>의 yaw가 π다. SLAM·Nav2는 이 TF로 스캔을 로봇 기준으로 돌려 쓴다.</p>'''),
                    code('cmd_vel_receiver.py — 모터 브리지', f'{WS}/src/motor_bridge/motor_bridge/cmd_vel_receiver.py', 'python', BY_SHARED, '''
<h4>핵심</h4>
<ul>
<li>100 ms마다 <code>V=&lt;mm/s&gt; VY=&lt;mm/s&gt; W=&lt;mrad/s&gt;</code> 송신, 0.5 s 명령이 없으면 0.</li>
<li>20 ms마다 telemetry를 읽어 <code>/odom</code>, TF, <code>/imu/data</code> 발행. 위치는 STM32가 적분한 값을 그대로 쓴다.</li>
<li>회전 속도만 ROS에서 <code>(R − L) ÷ wheel_track_m</code>로 계산 → 메카넘에서는 좌우 + 앞뒤 간격이어야 한다.</li>
</ul>'''),
                ],
            },
            {
                'id': 'ROS-6', 'title': 'Nav2 자율주행', 'status': 'wip', 'date': '2026-12-14',
                'summary': '''
<p>젯슨에서 SLAM(slam_toolbox)과 Nav2를 함께 돌려, 지도를 그리면서 RViz의 목표점까지 주행한다. 첫 주행 성공(사용자 육안 확인).</p>
<ul>
<li>전역 계획 Smac 2D, 지역 제어 MPPI(<code>Omni</code>: 옆 이동 사용), velocity smoother.</li>
<li>속도 제한: 앞 0.15 / 뒤 0.10 / 옆 0.15 m/s, 회전 0.5 rad/s (브리지 clamp ±0.2 m/s, ±0.5 rad/s보다 낮게).</li>
<li>footprint: 바퀴 바깥 기준 약 0.25 × 0.27 m 사각형.</li>
<li>SLAM을 젯슨으로 옮긴 이유: 와이파이 지연(일시적으로 핑 11 s) 때 노트북 SLAM이 스캔을 버림. 젯슨 안에서는 지연과 무관.</li>
</ul>
<p>다음: 진행 방향을 보고 가도록 MPPI 수정 → 같은 목표로 반복 측정 → 펌웨어 방향 유지 켬/끔 비교 → 저장 지도로 위치 추정 주행.</p>''',
                'issues': [
                    {'title': '비스듬한 방향 그대로 대각선 이동', 'status': 'open',
                     'symptom': '직진 경로에서도 로봇 앞이 경로 방향을 보지 않고 처음 방향 그대로 미끄러지듯 이동.',
                     'cause': 'MPPI <code>Omni</code> + 회전 억제(<code>TwirlingCritic</code>) + 진행 방향 맞추기 약함(<code>PathAngleCritic</code> 가중치 2, <code>forward_preference: false</code>). 펌웨어 방향 유지가 이를 보조.',
                     'fix': '수정안: <code>forward_preference: true</code>, 가중치 5, <code>TwirlingCritic</code> 제거. 실기 확인 전.'},
                    {'title': '펌웨어 방향 유지와 Nav2를 같이 쓸지', 'status': 'open',
                     'symptom': '펌웨어는 W=0일 때 엔코더+IMU로 방향을 고정한다. Nav2도 방향을 피드백으로 잡는다.',
                     'cause': '두 제어가 겹칠 수 있음. MPPI는 W가 0 근처를 오가서 보정이 켜졌다 꺼졌다 할 수 있음(추정).',
                     'fix': '켬/끔 비교 측정 예정. 끄기: SWD로 <code>robot.heading.max_corr_rad_s</code>(0x200002dc)를 0으로.'},
                ],
                'code': [
                    code('nav2_params.yaml — 메카넘 Nav2 설정', f'{WS}/src/robot_description/config/nav2_params.yaml', 'yaml', BY_CLAUDE, '''
<h4>구성</h4>
<ul>
<li><b>controller_server</b>: MPPI. 매 주기 1000개의 속도 궤적을 뽑아 비용(critic)이 가장 낮은 쪽으로 평균한다. critic 가중치가 "어떻게 움직이는 걸 좋아하나"를 정한다.</li>
<li><b>planner_server</b>: Smac 2D. 격자 위 최단 경로. <code>allow_unknown: true</code>라 아직 안 그린 곳으로도 계획한다(탐사 중).</li>
<li><b>costmap</b>: 지역(3 × 3 m, odom 기준)은 스캔만, 전역(map 기준)은 SLAM 지도 + 스캔. inflation 0.25 m.</li>
<li><b>velocity_smoother</b>: 가속 제한으로 출발·정지를 부드럽게.</li>
</ul>
<h4>실행</h4>
<p>젯슨: <code>ros2 launch robot_description slam.launch.py</code> → <code>ros2 launch nav2_bringup navigation_launch.py params_file:=…/nav2_params.yaml</code>. 노트북: RViz에서 2D Goal Pose.</p>'''),
                ],
            },
        ],
    },
    # ------------------------------------------------------------------ POWER
    {
        'id': 'POWER', 'title': 'POWER', 'sub': '전원 · 배터리',
        'desc': '젯슨은 UPS (C) 모듈(21700 3개)로, 모터는 1층 트레이의 3S 배터리로 따로 전원을 받는다.',
        'stages': [
            {
                'id': 'POWER-1', 'title': '젯슨 UPS 배터리 감시', 'status': 'ok', 'date': '2026-12-14',
                'summary': '''
<p>UPS 모듈의 INA219(I2C 버스 7, 주소 0x41, 션트 0.01 Ω)로 배터리 전압·전류를 읽어, 너무 낮으면 젯슨을 안전하게 끈다.
읽는 방식과 퍼센트 식은 Waveshare 공식 예제(<code>ina219.py</code>)와 같다. 2026-12-14 서비스 등록, 부팅 시 자동 실행.</p>
<ul>
<li>경고: 10 s 평균 ≤ 10.5 V(셀당 3.5 V) → 로그 + wall 메시지</li>
<li>종료: ≤ 9.9 V(셀당 3.3 V)가 30 s 이어지고 충전 중이 아니면 <code>systemctl poweroff</code></li>
<li>상태: <code>/run/ups_status.json</code>(1초마다), 화면 보기: <code>ups_watch.py</code></li>
</ul>
<h4>젯슨 전력 측정 (2026-12-11, 배터리 쪽 INA219 기준)</h4>
<table><tr><th>상태</th><th>배터리 출력</th><th>젯슨 모듈 VDD_IN</th></tr>
<tr><td>대기 (화면 없음, ROS 없음)</td><td>약 8.6 W</td><td>4.6 W</td></tr>
<tr><td>bringup (LiDAR·브리지) 10분</td><td>9.10 W (1.51 Wh)</td><td>4.85 W</td></tr></table>
<p>모듈 밖(캐리어 보드·USB·와이파이·변환 손실)에서 약 4 W를 쓴다. 전압 하락 속도로 추정한 셀 용량은 약 31 Wh(정격의 약 73 %, 확정 아님),
예상 사용 시간 약 3시간. 정확한 값은 완충→종료 전압 방전 시험으로 확인할 것.</p>''',
                'issues': [
                    {'title': 'I2C 미연결', 'status': 'fixed',
                     'symptom': '서비스 비활성, 젯슨 <code>VDD_IN</code>(약 5.26 V)은 내부 5 V 레일이라 배터리 전압이 아님.',
                     'cause': 'UPS 모듈의 I2C 선을 아직 젯슨에 연결하지 않았음.',
                     'fix': '연결 후 버스 7 주소 0x41에서 INA219 확인, <code>--dry-run</code> 확인 뒤 서비스 등록(2026-12-14).'},
                    {'title': '"1시간이면 배터리가 다 된다"', 'status': 'fixed',
                     'symptom': '완충 후 30분에 0.5–0.6 V가 떨어져 1시간이면 바닥난다고 판단.',
                     'cause': '리튬이온은 완충 직후 구간(12.6→12.0 V)에서 전압이 빨리 떨어진다. 실제 소비는 약 9 W.',
                     'fix': '배터리 쪽 전력을 직접 측정해 예상 시간 약 3시간으로 정정. 전압이 아니라 Wh로 판단한다.'},
                    {'title': '서비스가 설치돼 있지 않았음', 'status': 'fixed',
                     'symptom': '<code>systemctl is-active ups-monitor</code> → inactive, unit 파일 없음.',
                     'cause': '스크립트만 복사하고 systemd 등록을 하지 않았음.',
                     'fix': '<code>sudo cp ups-monitor.service /etc/systemd/system/ && sudo systemctl enable --now ups-monitor</code>'},
                ],
                'code': [
                    code('ups_monitor.py — 저전압 감시·종료', f'{WS}/tools/jetson/ups_monitor.py', 'python', BY_CLAUDE, '''
<h4>무엇을 하나</h4>
<p>1초마다 INA219 레지스터를 읽어 전압·전류를 구하고, 상태를 JSON 파일로 남기며, 저전압이면 경고 후 종료한다.</p>
<h4>핵심</h4>
<ul>
<li><b>INA219 읽기</b>: 레지스터가 big-endian이라 SMBus로 읽은 16비트의 바이트 순서를 바꾼다. 버스 전압 = (값 ≫ 3) × 4 mV, 전류 = 션트 전압 ÷ 0.01 Ω.</li>
<li><b>10초 이동 평균</b>: 모터가 출발하는 순간처럼 잠깐 전압이 처지는 것에 반응하지 않게 한다.</li>
<li><b>30초 유지 조건</b>: 위험 전압이 잠깐 찍혔다고 끄지 않는다.</li>
<li><b>충전 중이면 끄지 않음</b>: 전류가 +0.05 A 이상이면 충전 중으로 본다.</li>
<li><b>읽기 실패 시 끄지 않음</b>: 선이 빠졌다고 멀쩡한 젯슨을 끄면 안 된다. 경고만 한다.</li>
<li><code>--dry-run</code>: 판단만 출력하고 실제로 끄지 않는다. 처음 확인할 때 쓴다.</li>
</ul>
<h4>배울 점</h4>
<p>안전 장치는 "언제 동작하나"만큼 "언제 동작하면 안 되나"가 중요하다. 이 코드의 조건 대부분은 잘못 꺼지는 것을 막는 쪽이다.</p>'''),
                    code('ups-monitor.service — systemd 서비스', f'{WS}/tools/jetson/ups-monitor.service', 'ini', BY_CLAUDE, '''
<p>부팅 때 자동으로 <code>ups_monitor.py</code>를 root로 실행한다(종료 명령에 root 권한 필요). 죽으면 5초 뒤 다시 띄운다(<code>Restart=always</code>).
로그는 <code>journalctl -u ups-monitor -f</code>, 상태는 <code>cat /run/ups_status.json</code>.</p>'''),
                    code('ups_watch.py — 배터리 실시간 보기', f'{WS}/tools/jetson/ups_watch.py', 'python', BY_CLAUDE, '''
<h4>무엇을 하나</h4>
<p>서비스가 쓰는 JSON을 1초마다 읽어 전압·퍼센트·충전/방전·남은 시간(참고용)을 한 줄로 보여 준다. <code>--log</code>로 CSV 기록(방전 시험용).</p>
<h4>핵심</h4>
<ul>
<li>I2C를 직접 읽지 않고 파일을 읽어서 감시 서비스와 충돌하지 않는다. 서비스가 꺼져 있을 때만 <code>--direct</code>로 칩을 읽는다(읽기만).</li>
<li>전류 부호: + 충전, − 방전(공식 위키 기준). 어댑터가 꽂혀 있으면 젯슨은 어댑터로 돌고 배터리는 충전만 된다.</li>
<li>충전 중에는 전압이 0.1–0.3 V 높게 나와 퍼센트가 실제보다 높게 보인다.</li>
</ul>'''),
                ],
            },
            {
                'id': 'POWER-2', 'title': '주행 배터리 배선', 'status': 'wip', 'date': '2026-12-09',
                'summary': '''
<p>배터리를 1층 트레이에 두고, 충전 포트와 스위치는 위층 판에 둔다. 부품 구매 중.</p>
<pre><code>배터리 + ─ 퓨즈 15 A ─┬─ 충전 XT60 + (판에 고정)
                      └─ LED 스위치 [+] ─ [출력] ─ MDD10A ×2 +
                         LED 스위치 [GND] ─┐ (얇은 선)
배터리 − ─────────────┬────────────────────┴─ MDD10A ×2 −
                      └─ 충전 XT60 −
밸런스: JST-XH 4핀 연장선(30 cm) → 판 위로</code></pre>
<ul>
<li>스위치: 12 V 20 A 표기 LED 로커 3핀(정격 표기는 그대로 믿지 않고 발열 확인).</li>
<li>압착기 없이 탭 단자에 직접 납땜 + 수축튜브. MDD10A 나사 단자에는 납을 먹이지 않는다.</li>
<li>연장선 연결 후 셀 전압 순서(1셀분 → 2셀분 → 3셀분) 확인 후 충전.</li>
</ul>''',
                'issues': [],
                'code': [],
            },
        ],
    },
    # ------------------------------------------------------------------ CAMERA
    {
        'id': 'CAMERA', 'title': 'CAMERA', 'sub': 'Orbbec Astra Pro · 사람 인식 · 3D 장애물',
        'desc': 'Orbbec Astra Pro(깊이 + RGB) 도착(2026-12-14). 정규 과정: 연결 → ROS 토픽 → 장착·TF → 사람 인식 → 깊이 장애물. '
                '원칙(2026-12-16): 카메라 기능은 MPPI 제어 주기(20 Hz)를 지키는 범위에서만 넣는다. 전체 해상도 점군은 만들지 않는다.',
        'stages': [
            {
                'id': 'CAMERA-1', 'title': '카메라 선택', 'status': 'ok', 'date': '2026-12-14',
                'summary': '''
<p>Orbbec Astra Pro로 결정, 물품 도착.</p>
<ul>
<li>Astra Pro: 깊이 0.6–8 m, RGB가 일반 웹캠(UVC)으로도 잡힘, 젯슨 + Humble 커뮤니티 사례 있음.</li>
<li>Carmine 1.09(탈락): 깊이 0.35–1.4 m, 단종, 젯슨 ROS 2 사례 못 찾음, USB 3 문제 보고.</li>
<li>근거리(0.6 m 안쪽)는 LiDAR가 보고 있어서 Astra Pro의 사각지대 영향이 작다.</li>
</ul>''',
                'issues': [],
                'code': [],
            },
            {
                'id': 'CAMERA-2', 'title': '젯슨 연결과 드라이버', 'status': 'wip', 'date': '2026-12-15',
                'summary': '''
<p>젯슨에 <code>orbbec/ros2_astra_camera</code>(<code>~/astra_ws</code>) 설치·빌드 완료(Release, 약 2분 34초). 패키지 <code>libuvc-dev</code>, <code>ros-humble-image-publisher</code>, <code>ros-humble-camera-info-manager</code>, udev 규칙 <code>56-orbbec-usb.rules</code>.</p>
<p>토픽 주기(젯슨, SLAM + Nav2 동시 실행, 10초 측정):</p>
<table>
<tr><th>토픽</th><th>젯슨</th><th>노트북</th></tr>
<tr><td>컬러</td><td>25.7 Hz</td><td>30.1 Hz</td></tr>
<tr><td>깊이</td><td>25.1 Hz (최대 간격 419 ms)</td><td>29.7 Hz</td></tr>
<tr><td>IR</td><td>29.3 Hz</td><td>29.7 Hz</td></tr>
<tr><td>점군</td><td>15.2 Hz</td><td>29.7 Hz</td></tr>
</table>
<p>SSD 온도(로봇 정지, 각 약 15분):</p>
<table>
<tr><th>조건</th><th>SSD 쓰기</th><th>SSD 온도</th><th>CPU</th></tr>
<tr><td>SLAM + Nav2</td><td>평균 12 KB/s</td><td>39–41 °C</td><td>16 %</td></tr>
<tr><td>+ 카메라</td><td>평균 11 KB/s</td><td>41–44 °C (한 번 60 °C, 원인 미확인)</td><td>29 %</td></tr>
<tr><td>+ 센서 전체 rosbag 기록</td><td>평균 64 MB/s</td><td>403초 만에 75 °C (안전 기준)</td><td>86 %</td></tr>
</table>
<ul>
<li>주행(SLAM·Nav2·카메라)만으로는 SSD 온도 문제 없음. 영상·점군 원본을 계속 기록하는 것은 방열 없이 불가.</li>
<li>드라이버(<code>astra_camera_node</code>)가 코어 1개의 약 53%를 씀. 점군 1장 4.92 MB, 깊이 영상 1장 0.61 MB(약 8배).</li>
</ul>
<p>남은 것: 점군 끄고(<code>enable_point_cloud:=false</code>) CPU·MPPI 주기 누락 측정, 노트북 RViz 확인(압축 영상), 충전기 뺀 상태의 추가 전력.</p>
<p>통과 기준: 깊이·RGB 토픽이 젯슨에서 안정된 주기로 나오고, 카메라를 켜도 MPPI 주기 누락이 늘지 않는다. 추가 전력 기록.</p>''',
                'issues': [
                    {'title': '백그라운드 실행한 launch가 SIGINT를 무시', 'status': 'fixed',
                     'symptom': 'Ctrl+C와 같은 SIGINT를 보내도 카메라·SLAM·Nav2 launch가 꺼지지 않음.',
                     'cause': '셸에서 <code>&amp;</code>로 띄운 프로세스는 SIGINT가 무시되도록 설정되고 하위 노드에 이어짐.',
                     'fix': 'SIGTERM으로 launch → 남은 노드 순서로 종료. 카메라 노드는 끈 뒤 남았는지 확인.'},
                    {'title': '노드를 꺼도 LiDAR 모터가 계속 돎', 'status': 'open',
                     'symptom': '<code>sllidar_node</code> 종료, <code>/stop_motor</code> 호출(응답 정상) 후에도 C1이 계속 회전.',
                     'cause': '미확인. C1이 소프트웨어 모터 정지를 지원하는지 확인 안 함.',
                     'fix': 'USB를 뽑아 정지. 운용 방법 결정 필요.'},
                ],
                'code': [],
            },
            {
                'id': 'CAMERA-3', 'title': '장착 위치와 URDF · TF', 'status': 'todo', 'date': '2026-12-14',
                'summary': '''
<p>할 일: 장착 위치·높이·방향 실측 → URDF에 <code>camera_link</code> 추가 → 깊이 점군이 LiDAR 스캔과 같은 벽에 겹치는지 확인.</p>
<p>통과 기준: RViz에서 깊이 점군과 LiDAR 스캔이 같은 벽 위에 놓인다(어긋남 수 cm 이내).</p>''',
                'issues': [],
                'code': [],
            },
            {
                'id': 'CAMERA-4', 'title': '사람 인식', 'status': 'todo', 'date': '2026-12-14',
                'summary': '''
<p>할 일: RGB 영상에서 사람 검출(젯슨 GPU 사용 모델) → 깊이로 사람까지 거리·방향 계산 → ROS 토픽으로 발행.</p>
<ul>
<li>검출은 처음부터 GPU(TensorRT). CPU 검출은 동작 확인용으로만 쓴다(CPU를 차지하면 SLAM·제어가 같이 느려짐).</li>
<li>거리는 점군이 아니라 검출 박스 안 깊이 값의 중앙값으로 구한다.</li>
<li>추론이 느리면 프레임을 쌓지 않고 버린다(큐 1 + 처리 중 표시).</li>
<li>CPU·GPU 백엔드가 같은 토픽·메시지(<code>vision_msgs/Detection2DArray</code>)를 내게 해서 뒤 단계가 바뀌지 않게 한다.</li>
<li>사람 앞 정지는 LiDAR 정지·명령 타임아웃·비상 정지 위에 얹는 보조 층으로 둔다.</li>
</ul>
<p>통과 기준: 1–4 m 안의 사람을 검출하고 거리 오차를 실측과 비교해 기록. 젯슨 처리 속도(FPS)와 전력 기록.</p>''',
                'issues': [],
                'code': [],
            },
            {
                'id': 'CAMERA-5', 'title': '깊이 장애물을 Nav2에 추가', 'status': 'todo', 'date': '2026-12-14',
                'summary': '''
<p>할 일: LiDAR 평면(바닥 + 184 mm)보다 낮거나 높은 장애물을 깊이로 잡아 Nav2 costmap에 넣는다.</p>
<ul>
<li>드라이버의 전체 해상도 점군(30만 점)은 끄고, 깊이 영상에서 줄인 점군을 따로 만든다(예: 1/4 → 160×120). 바닥 근처 점은 버린다.</li>
<li>주기는 5–10 Hz로 낮춘다(0.2 m/s에서 10 Hz면 한 번에 2 cm).</li>
<li>먼저 <code>depthimage_to_laserscan</code>(한 높이 띠)으로 가볍게 시작하고, 낮은 장애물이 필요하면 줄인 점군 + voxel layer로 바꾼다. Nav2가 받는 토픽 이름을 먼저 정해 두어 바꿔도 Nav2 설정만 바뀌게 한다.</li>
<li>판정: 줄이는 순서(주기 → 해상도)를 다 써도 MPPI 주기 누락이 늘면 카메라 장애물 입력을 뺀다.</li>
<li>시험에 LiDAR가 못 보는 낮은 물체와 카메라가 못 보는 유리·검은 물체를 둘 다 넣는다.</li>
</ul>
<p>통과 기준: LiDAR에 안 보이는 낮은 물체 앞에서 Nav2가 멈추거나 돌아간다. 카메라 입력을 켜도 MPPI 주기 누락이 늘지 않는다.</p>
<p>3D 지도(RTAB-Map 등)는 그 뒤 단계: 지도 만들 때만 쓰고 주행은 저장 지도로 하는 방식을 측정 후 결정.</p>''',
                'issues': [],
                'code': [],
            },
        ],
    },
]


# ---------------------------------------------------------------- 커리큘럼 (순서)
# 과정을 순서대로 따라간다. 각 과정 = 목표 + 할 일(체크) + 통과 기준. 통과해야 다음 과정으로.
# 할 일: (완료 여부, 내용, 관련 단계 ID 또는 None)
CURRICULUM = [
    {'title': '하드웨어와 펌웨어 기초', 'stages': ['MCU-1', 'MCU-2', 'MCU-3'],
     'goal': '바퀴 4개를 원하는 속도로 돌리고, 상위 컴퓨터와 명령·상태를 주고받는다.',
     'tasks': [(True, '메카넘 역기구학과 바퀴별 PI 속도 제어', 'MCU-1'),
               (True, 'serial 명령(V, VY, W)과 telemetry', 'MCU-2'),
               (True, '엔코더 풀업·방향 점검, CPR 실측', 'MCU-3')],
     'gate': '바퀴를 띄운 상태와 바닥에서 목표 속도를 따라가고, 통신이 끊기지 않는다.'},
    {'title': '자세 센서 (IMU)', 'stages': ['IMU-1', 'IMU-2'],
     'goal': 'BNO085로 로봇 방향을 정확히 알고, 직진할 때 방향을 유지한다.',
     'tasks': [(True, 'BNO085 연결, yaw 배율 보정', 'IMU-1'),
               (True, 'IMU 기준 정밀 회전', 'IMU-2'),
               (True, '방향 유지(heading hold): 엔코더 P + IMU P·I', 'MCU-1'),
               (True, '1층 재장착 후 정지·회전·직진 잡음 확인 (2026-12-11, 12-14)', None)],
     'gate': '제자리 360° 왕복에서 IMU 오차 1° 이내, 직진 500 mm에서 방향 변화 ±0.1°.'},
    {'title': 'LiDAR', 'stages': ['SCAN-1', 'SCAN-2'],
     'goal': 'C1 스캔을 ROS에서 받고, 장착 방향을 측정한다.',
     'tasks': [(True, 'C1 연결, RViz 확인', 'SCAN-1'),
               (True, '장착 방향 측정 (뒤 방향, yaw 약 180°)', 'SCAN-2')],
     'gate': 'RViz에서 스캔이 실제 벽 방향과 맞는다.'},
    {'title': '주행 실측과 보정', 'stages': ['MCU-4', 'ROS-5'],
     'goal': '엔코더로 잰 거리·회전이 실제와 맞는지 확인한다.',
     'tasks': [(True, '십자·사각·원·대각선 주행 시험', 'MCU-4'),
               (True, '앞뒤 500 mm × 5회씩: 배율 0.997 → 바퀴 둘레 유지', 'ROS-5'),
               (True, '좌우 500 mm × 5회씩: 2–4 % 덜 감 → SLAM에 맡김', 'ROS-5'),
               (True, '회전 360°: 엔코더가 약 0.85 % 작게 잼 → IMU로 보정', 'ROS-5')],
     'gate': '앞뒤 오차 1 % 이내. 남는 오차의 원인을 알고 있다.'},
    {'title': '젯슨 운영 (통신·전원)', 'stages': ['ROS-1', 'POWER-1', 'POWER-2'],
     'goal': '젯슨을 화면 없이 원격으로 쓰고, 배터리로 안전하게 돌린다.',
     'tasks': [(True, '젯슨 ↔ 노트북 DDS 통신, SSH 별칭, 와이파이 전환 스크립트', 'ROS-1'),
               (True, 'UPS 배터리 감시·자동 종료 서비스, 실시간 보기', 'POWER-1'),
               (True, '젯슨 전력 측정: 약 9 W, 예상 약 3시간', 'POWER-1'),
               (False, '주행 배터리 배선 정리 (스위치·퓨즈·충전 포트)', 'POWER-2'),
               (False, '젯슨 배터리 방전 시험 (완충 → 종료 전압, Wh 확정)', 'POWER-1')],
     'gate': '배터리로 SLAM·Nav2를 돌리는 동안 꺼지지 않고, 낮아지면 안전하게 종료된다.'},
    {'title': 'ROS 정식 구성 (URDF · 브리지 · EKF)', 'stages': ['ROS-5'],
     'goal': '시험용 값을 정식 패키지에 반영해, TF와 odom이 실제 로봇과 맞게 한다.',
     'tasks': [(True, 'URDF: 차체·LiDAR·IMU 실측 위치', 'ROS-5'),
               (True, '브리지: 옆 이동(VY), wheel_track_m 0.3519', 'ROS-5'),
               (True, 'EKF: 방향은 IMU, 거리는 엔코더', 'ROS-5'),
               (True, '젯슨 배포와 TF 확인', 'ROS-5')],
     'gate': 'RViz의 로봇 모델·스캔·odom이 실물과 같은 위치·방향을 가리킨다.'},
    {'title': 'SLAM 지도', 'stages': ['ROS-2'],
     'goal': '젯슨에서 지도를 만들고 저장한다.',
     'tasks': [(True, '노트북 SLAM 시험', 'ROS-2'),
               (True, 'SLAM을 젯슨으로 이동 (와이파이 지연에 강하게)', 'ROS-6'),
               (True, '지도 저장 (room1)', None),
               (False, '저장 지도로 위치 추정 모드 (localization)', None)],
     'gate': '같은 방을 다시 돌아도 벽이 두 겹으로 그려지지 않는다.'},
    {'title': 'Nav2 자율주행', 'stages': ['ROS-6'], 'current': True,
     'goal': 'RViz에서 찍은 목표점까지 장애물을 피해 간다.',
     'tasks': [(True, '메카넘 Nav2 설정 (Smac 2D + MPPI Omni), 첫 주행', 'ROS-6'),
               (False, '진행 방향을 보고 가도록 MPPI 수정', 'ROS-6'),
               (False, '같은 목표로 반복 측정 (도착 오차, 경로 추종, 시간)', 'ROS-6'),
               (False, '펌웨어 방향 유지 켬/끔 비교', 'ROS-6'),
               (False, 'collision monitor (가까운 장애물 비상 정지)', None),
               (False, '저장 지도 + 위치 추정으로 주행', None)],
     'gate': '목표 3곳에 각각 3회 도착, 도착 오차 10 cm · 10° 이내, 충돌 없음.'},
    {'title': '카메라 (Orbbec Astra Pro)', 'stages': ['CAMERA-1', 'CAMERA-2', 'CAMERA-3', 'CAMERA-4', 'CAMERA-5'],
     'goal': '사람을 알아보고, LiDAR가 못 보는 높이의 장애물을 피한다.',
     'tasks': [(True, '카메라 선택 · 도착', 'CAMERA-1'),
               (True, '젯슨 드라이버 설치·빌드, 토픽 주기, SSD 온도 측정', 'CAMERA-2'),
               (False, '드라이버 점군 끄고 CPU·MPPI 주기 누락 측정, 추가 전력', 'CAMERA-2'),
               (False, '장착 위치 실측, URDF camera_link, 점군-스캔 정합', 'CAMERA-3'),
               (False, '사람 인식(GPU) + 박스 안 깊이로 거리·방향', 'CAMERA-4'),
               (False, '깊이 장애물을 Nav2 costmap에 추가 (가상 스캔 → 줄인 점군, 5–10 Hz)', 'CAMERA-5'),
               (False, '3D 지도 (지도 만들 때만, 측정 후 결정)', None)],
     'gate': '사람까지 거리를 실측과 비교해 기록하고, 낮은 장애물 앞에서 Nav2가 멈춘다. 카메라를 켜도 MPPI 주기 누락이 늘지 않는다.'},
    {'title': '통합: 탐사와 임무', 'stages': ['ROS-3', 'ROS-4'],
     'goal': '노트북 없이 스스로 지도를 만들고, 사람을 찾아가거나 따라간다.',
     'tasks': [(True, '반응형 회피 주행 시험', 'ROS-3'),
               (True, 'Frontier 탐사 시험', 'ROS-4'),
               (False, '탐사 막힘 복구 (후진·회전)', 'ROS-4'),
               (False, 'Nav2 기반 탐사로 전환', None),
               (False, '사람 찾아가기 / 따라가기', None)],
     'gate': '처음 보는 방을 혼자 탐사해 지도를 완성하고, 지정한 사람 앞까지 간다.'},
]


def build_curriculum():
    ids = {s['id']: (c['title'], s['status']) for c in CATEGORIES for s in c['stages']}
    with open(os.path.join(HERE, 'index.html'), encoding='utf-8') as f:
        idx = f.read()
    head = idx[:idx.index('</style>')].replace('<title>메카넘 로봇 프로젝트 로드맵</title>',
                                              '<title>커리큘럼 — 메카넘 로봇</title>')
    total = sum(len(ph['tasks']) for ph in CURRICULUM)
    done = sum(1 for ph in CURRICULUM for t in ph['tasks'] if t[0])
    navs, body = [], []
    for n, ph in enumerate(CURRICULUM, 1):
        d = sum(1 for t in ph['tasks'] if t[0])
        k = len(ph['tasks'])
        if d == k:
            st, cls = '완료', 'ok'
        elif ph.get('current'):
            st, cls = '지금 여기', 'now'
        elif d:
            st, cls = '진행 중', 'warn'
        else:
            st, cls = '예정', 'todo'
        navs.append(f'<a href="#c{n}"><span class="dot2 {cls}"></span>{n}. {ph["title"]}</a>')
        rows = ''
        for ok, text, sid in ph['tasks']:
            link = f' <a class="sid" href="stages.html#{sid}">{sid}</a>' if sid and sid in ids else ''
            rows += f'<li class="{"done" if ok else ""}"><span class="box">{"✓" if ok else ""}</span>{text}{link}</li>'
        stl = ' · '.join(f'<a href="stages.html#{x}">{x}</a>' for x in ph['stages'] if x in ids)
        body.append(f'''
<section class="phase {cls}" id="c{n}">
  <div class="phead"><span class="num">{n}</span><h2>{ph['title']}</h2><span class="pst {cls}">{st}</span>
  <span class="cnt2">{d} / {k}</span></div>
  <p><b>목표</b> {ph['goal']}</p>
  <ul class="tasks">{rows}</ul>
  <p class="gate2"><b>통과 기준</b> {ph['gate']}</p>
  <p class="sub">관련 단계: {stl}</p>
</section>''')
    pct = round(done / total * 100)
    out = head + f'''
  .phase {{ border: 1px solid var(--line); border-radius: 10px; padding: 4px 18px 10px; margin: 18px 0; background: var(--card); }}
  .phase.now {{ border: 2px solid var(--accent); }}
  .phead {{ display: flex; align-items: center; gap: 10px; flex-wrap: wrap; }}
  .phead h2 {{ border: 0; margin: 12px 0 4px; padding: 0; font-size: 19px; }}
  .num {{ display: inline-flex; width: 28px; height: 28px; border-radius: 50%; align-items: center; justify-content: center;
    background: var(--code); font-weight: 700; }}
  .phase.ok .num {{ background: var(--ok); color: #fff; }} .phase.now .num {{ background: var(--accent); color: #fff; }}
  .pst {{ font-size: 12px; font-weight: 600; padding: 1px 8px; border-radius: 10px; border: 1px solid currentColor; }}
  .pst.ok {{ color: var(--ok); }} .pst.now {{ color: var(--accent); }} .pst.warn {{ color: var(--warn); }} .pst.todo {{ color: var(--todo); }}
  .cnt2 {{ color: var(--muted); font-size: 13px; }}
  ul.tasks {{ list-style: none; padding: 0; margin: 6px 0; }}
  ul.tasks li {{ display: flex; gap: 8px; align-items: baseline; padding: 2px 0; max-width: none; }}
  ul.tasks .box {{ flex: 0 0 18px; height: 18px; border: 1.5px solid var(--line); border-radius: 4px; text-align: center;
    line-height: 16px; font-size: 13px; color: #fff; }}
  ul.tasks li.done .box {{ background: var(--ok); border-color: var(--ok); }}
  ul.tasks li.done {{ color: var(--muted); }}
  a.sid {{ font-size: 12px; color: var(--accent); text-decoration: none; border: 1px solid var(--line); border-radius: 4px; padding: 0 5px; }}
  .gate2 {{ border-left: 3px solid var(--accent); padding: 4px 10px; background: color-mix(in srgb, var(--accent) 6%, transparent); }}
  .dot2 {{ display: inline-block; width: 8px; height: 8px; border-radius: 50%; margin-right: 6px; background: var(--line); }}
  .dot2.ok {{ background: var(--ok); }} .dot2.now {{ background: var(--accent); }} .dot2.warn {{ background: var(--warn); }}
</style>
</head>
<body>
<div class="layout">
<nav>
  <div class="brand">메카넘 로봇 로드맵</div>
  <a href="index.html">로드맵</a>
  <a href="curriculum.html"><b>커리큘럼</b></a>
  <a href="stages.html">단계 페이지 →</a>
  <hr style="border:0;border-top:1px solid var(--line);margin:10px 0">
  {''.join(navs)}
  <div class="progress">전체 할 일 {done} / {total}<div class="bar"><div style="width:{pct}%"></div></div></div>
</nav>
<main>
<header class="hero">
  <div class="kicker">커리큘럼 · 순서대로 따라가는 과정</div>
  <h1>메카넘 로봇 커리큘럼</h1>
  <div class="sub">각 과정은 목표 → 할 일 → 통과 기준 순서다. 통과 기준을 실측으로 확인해야 다음 과정으로 넘어간다.
  할 일 옆의 단계 ID를 누르면 그 단계의 진행 요약과 코드로 간다.</div>
</header>
{''.join(body)}
<footer>완료 표시는 실제로 확인한 것만 적는다. 새 작업이 생기면 해당 과정의 할 일에 추가한다.</footer>
</main>
</div>
</body>
</html>
'''
    with open(os.path.join(HERE, 'curriculum.html'), 'w', encoding='utf-8') as f:
        f.write(out)
    print(f'curriculum.html: 과정 {len(CURRICULUM)}, 할 일 {done}/{total}')


# ---------------------------------------------------------------------- 렌더링
def esc(s):
    return html.escape(s, quote=False)


def badge(st):
    name, cls = STATUS[st]
    return f'<span class="badge {cls}">{name}</span>'


def render_code(c, sid, i):
    with open(c['path'], encoding='utf-8') as f:
        src = f.read()
    n = src.count('\n') + (0 if src.endswith('\n') else 1)
    name = os.path.basename(c['path'])
    cid = f'{sid}-code{i}'
    return f'''
<div class="codeblock">
  <div class="codehead"><b>{esc(c['label'])}</b> <span class="by">{esc(c['by'])}</span></div>
  <div class="explain">{c['explain']}</div>
  <details>
    <summary>전체 코드 보기 — <code>{esc(name)}</code> ({n}줄)</summary>
    <div class="codetools"><button class="copy" data-target="{cid}">복사</button></div>
    <pre><code id="{cid}" class="language-{c['lang']}">{esc(src)}</code></pre>
  </details>
</div>'''


def render_issue(iss, sid, j):
    iid = f'{sid}-E{j}'
    return iid, f'''
<section class="panel" id="p-{iid}" data-id="{iid}" hidden>
  <div class="crumb">{sid} › 세부·오류</div>
  <h2>{iss['title']} {badge(iss['status'])}</h2>
  <dl class="issue">
    <dt>증상</dt><dd>{iss['symptom']}</dd>
    <dt>원인</dt><dd>{iss['cause']}</dd>
    <dt>조치</dt><dd>{iss['fix']}</dd>
  </dl>
  <p><a href="#{sid}">← {sid} 단계로</a></p>
</section>'''


def build():
    tree, panels = [], []
    total = sum(len(c['stages']) for c in CATEGORIES)
    done = sum(1 for c in CATEGORIES for s in c['stages'] if s['status'] == 'ok')

    # 홈 패널
    cards = ''.join(
        f'''<a class="card" href="#{c['id']}"><div class="ctitle">{c['title']}</div>
<div class="csub">{c['sub']}</div>
<div class="cmeta">{sum(1 for s in c['stages'] if s['status'] == 'ok')} / {len(c['stages'])} 완료</div></a>'''
        for c in CATEGORIES)
    panels.append(f'''
<section class="panel" id="p-home" data-id="home">
  <h1>단계</h1>
  <p class="sub">큰 카테고리부터 잡고, 진행하면서 세부 단계와 오류를 아래에 추가한다. 왼쪽에서 카테고리 → 단계 → 세부·오류 순으로 펼쳐진다.
  각 단계에는 진행 요약과, 그 단계에서 쓴 코드의 설명과 전체 코드가 있다.</p>
  <p>완료 {done} / 전체 {total} 단계</p>
  <div class="cards">{cards}</div>
  <p class="sub">코드 작성 구분: <b>{BY_CLAUDE}</b> = Claude가 작성 · <b>{BY_SHARED}</b> · <b>{BY_CUBE}</b> = CubeMX 생성 파일의 USER CODE 구역에 추가.</p>
</section>''')

    for c in CATEGORIES:
        stage_items = []
        rows = ''
        for s in c['stages']:
            rows += f'<tr><td><a href="#{s["id"]}">{s["id"]}</a></td><td>{s["title"]}</td><td>{badge(s["status"])}</td><td>{s["date"]}</td></tr>'
            issue_items = []
            issue_panels = []
            for j, iss in enumerate(s['issues'], 1):
                iid, p = render_issue(iss, s['id'], j)
                issue_panels.append(p)
                issue_items.append(
                    f'<li><a class="node issue-node" href="#{iid}" data-id="{iid}">'
                    f'<span class="dot {STATUS[iss["status"]][1]}"></span>{esc_title(iss["title"])}</a></li>')
            codes = ''.join(render_code(cd, s['id'], i) for i, cd in enumerate(s['code'], 1))
            if not codes:
                codes = '<p class="sub">이 단계에는 올린 코드가 없다.</p>'
            issue_list = ''
            if s['issues']:
                issue_list = '<h3>세부·오류</h3><ul class="issuelist">' + ''.join(
                    f'<li>{badge(i["status"])} <a href="#{s["id"]}-E{k}">{i["title"]}</a></li>'
                    for k, i in enumerate(s['issues'], 1)) + '</ul>'
            panels.append(f'''
<section class="panel" id="p-{s['id']}" data-id="{s['id']}" hidden>
  <div class="crumb"><a href="#{c['id']}">{c['title']}</a> › {s['id']}</div>
  <h2>{s['id']} · {s['title']} {badge(s['status'])}</h2>
  <div class="date">기록 {s['date']}</div>
  <h3>진행 요약</h3>
  {s['summary']}
  {issue_list}
  <h3>코드</h3>
  {codes}
</section>''')
            panels.extend(issue_panels)
            sub = f'<ul class="lvl3" hidden>{"".join(issue_items)}</ul>' if issue_items else ''
            stage_items.append(
                f'<li><a class="node stage-node" href="#{s["id"]}" data-id="{s["id"]}">'
                f'<span class="dot {STATUS[s["status"]][1]}"></span>{s["id"]} {esc_title(s["title"])}'
                f'{" <span class=cnt>" + str(len(s["issues"])) + "</span>" if s["issues"] else ""}</a>{sub}</li>')
        panels.append(f'''
<section class="panel" id="p-{c['id']}" data-id="{c['id']}" hidden>
  <div class="crumb">단계 › {c['title']}</div>
  <h2>{c['title']} <span class="sub">— {c['sub']}</span></h2>
  <p>{c['desc']}</p>
  <table><tr><th>ID</th><th>단계</th><th>상태</th><th>기록</th></tr>{rows}</table>
</section>''')
        tree.append(
            f'<li><a class="node cat-node" href="#{c["id"]}" data-id="{c["id"]}">'
            f'<span class="caret">▸</span>{c["title"]} <span class="csub2">{c["sub"]}</span></a>'
            f'<ul class="lvl2" hidden>{"".join(stage_items)}</ul></li>')

    with open(os.path.join(HERE, 'stages.template.html'), encoding='utf-8') as f:
        tpl = f.read()
    out = tpl.replace('{{TREE}}', ''.join(tree)).replace('{{PANELS}}', ''.join(panels))
    with open(os.path.join(HERE, 'stages.html'), 'w', encoding='utf-8') as f:
        f.write(out)
    print(f'stages.html: 카테고리 {len(CATEGORIES)}, 단계 {total}')


def esc_title(t):
    # 제목 안의 <code> 등은 트리에서 글자만 보이게 태그를 뺀다.
    import re
    return re.sub(r'<[^>]+>', '', t)


if __name__ == '__main__':
    build()
    build_curriculum()
