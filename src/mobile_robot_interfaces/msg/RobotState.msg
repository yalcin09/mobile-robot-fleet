# Filodaki bir robotun anlık durumu. Robot ajanı yayınlar, filo yöneticisi toplar.

uint8 STATE_IDLE = 0        # boşta, görev bekliyor
uint8 STATE_MOVING = 1      # rotada ilerliyor (loaded alanına göre boş/yüklü)
uint8 STATE_WAITING = 2     # trafik ya da engel yüzünden bekliyor
uint8 STATE_LOADING = 3     # yük alıyor
uint8 STATE_UNLOADING = 4   # yük bırakıyor
uint8 STATE_CHARGING = 5    # şarjda
uint8 STATE_MAPPING = 6     # harita çıkarıyor
uint8 STATE_ERROR = 7       # müdahale gerekiyor
uint8 STATE_OFFLINE = 8     # yöneticinin gözünde haberleşme yok
uint8 STATE_MANUAL = 9      # operatör elle sürüyor

builtin_interfaces/Time stamp
string name
uint8 state
bool loaded
string load_id

float64 x                   # map frame [m]
float64 y
float64 yaw                 # [rad]
float32 linear_speed        # [m/s]
float32 angular_speed       # [rad/s]
float32 battery             # [%]

string task_id
string current_node         # yol ağında en son geçtiği düğüm
string goal_node
string[] path               # kalan rota düğümleri
uint32 progress             # path içinde izin verilen son düğüm indeksi

# Lokalizasyon sağlığı
float32 position_std        # global EKF konum belirsizliği [m]
bool wheel_slip
uint8 markers_visible
string vio_status

string message              # insan okuyabilir açıklama (ör. "engel: 0.8 m")
