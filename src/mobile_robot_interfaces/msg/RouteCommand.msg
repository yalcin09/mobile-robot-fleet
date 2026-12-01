# Filo yöneticisinden robota rota. Yönetici trafik durumuna göre allowed_index'i
# ilerletiyor; robot o düğümün ötesine geçmiyor.

uint8 ACTION_NONE = 0
uint8 ACTION_PICK = 1
uint8 ACTION_DROP = 2
uint8 ACTION_CHARGE = 3
uint8 ACTION_PARK = 4

string task_id
string[] nodes              # rota düğüm adları
float64[] xs                # düğüm koordinatları (map)
float64[] ys
float64 goal_yaw            # son düğümde dönülecek yön [rad], NaN = serbest
uint32 allowed_index        # robotun gidebileceği son düğüm
uint8 action                # rota sonunda yapılacak iş
string load_id
float32 max_speed           # [m/s]
bool reverse_start          # ilk parçayı geri geri sür (istasyon sehpasının altından çıkış)
float32[] speed_limits      # parça başına hız sınırı (i -> i+1) [m/s]; boşsa max_speed
bool[] bypass_ok            # parça başına engelin etrafından dolaşmaya izin (dar koridor, geçit: hayır)
