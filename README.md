# robotnik_telegram

The robotnik_telegram package, telegram server to send messages through ROS 

## Installation

This package dependes on the following packages:


* [robotnik_msgs](https://github.com/RobotnikAutomation/robotnik_msgs.git)

```bash
git clone https://github.com/RobotnikAutomation/robotnik_msgs
```

* [rcomponent](https://github.com/RobotnikAutomation/rcomponent.git)

```bash
git clone https://github.com/RobotnikAutomation/rcomponent
```

Install the package:

```bash
git clone https://github.com/RobotnikAutomation/robotnik_telegram.git
```

Install other ros dependencies:

```bash
rosdep install --from-path src --ignore-src -y -r
```

Build the package:

```bash
catkin build
source devel/setup.bash
```
## Bot creation
To send messages via telegram you need to create a bot to get the token. To do this, a link is left here where the steps to follow to create it are explained.

* [Create a Bot](https://atareao.es/tutorial/crea-tu-propio-bot-para-telegram/)

On the other hand, you also need to get the user id. To do this, follow the steps that appear in the following link.
  
* [User IDs](https://www.technobezz.com/how-to-find-user-ids-in-telegram/)

In this way, the necessary parameters are obtained to send messages by telegram. The last step would be to open the Talagram application and start a conversation with the created bot and write /start. The messages will then arrive in this chat.

## Package configuration
This package needs the user ID and the Bot token to be able to send messages. So that, edit the following file:

```bash
config/msg_config.yaml
```
Fill the fields with your Bot configuration like in this example:
```bash
telegram:
  token: "678863201:BAFyeeSDj6fKWC2FJ1BStNAVCPADTXagqBA"
  default_recipients: 
    - "1234567890"
    - "0987654321"
  
```

## Bringup

Launch the package:
```bash
roslaunch robotnik_telegram msg_manager.launch
```

Send a message to the default recipients:
```bash
rosservice call /robotnik_telegram/send_telegram "recipients: []
status: {id: 0, description: '', type: '', message: ''}
uuid: ''
datetime: ''
files_to_upload: []"
```

Send a message to specific recipients:
```bash
rosservice call /robotnik_telegram/send_telegram "recipients: ['recipient1_id', 'recipient2_id']
status: {id: 0, description: '', type: '', message: ''}
uuid: ''
datetime: ''
files_to_upload: []"
```

Send a message to specific recipients including some file attachments:
```bash
rosservice call /robotnik_telegram/send_telegram "recipients: ['recipient1_id', 'recipient2_id']
status: {id: 0, description: '', type: '', message: ''}
uuid: ''
datetime: ''
files_to_upload: ['image1.png', 'video1.mkv']"
```

## 1. msg_manager

It sends messages using the Telegram Bot API

### 1.1 Parameters

* telegram/token (string, default: 1234567891:AAHqLv9VZTA-8dYdGcxLPYVPWTs_eJeOyS4):
  Token for sending messages via the Telegram Bot API
* telegram/default_recipients (List[string], default: ['1234567891']):
  List of default recipients to which the message will be sent

### 1.2 Published Topics
* /msg_manager/state (robotnik_msgs/State):
  Node health

### 1.3 Services
* /robotnik_telegram/send_telegram (robotnik_alarms_msgs/SendAlarms)
  Service to send alarm emails
### Persistent outbox

The service acknowledges local persistence, not delivery. Each request, its
recipients and file contents are saved in SQLite; the bot token is not stored.
Each message and each file for each recipient is a separate operation. Completed
operations are recorded, so a later failure normally does not resend them. If a
request contains an unreadable file or invalid/empty recipients, it is rejected
before it is queued. The queue resumes after restart or network recovery.
Pending operations are retried in FIFO order (a failure blocks subsequent
operations). Both sent and pending requests expire 30 days after enqueue;
cleanup runs at startup in ready state and hourly thereafter. A request can
therefore expire without being delivered. The database contains messages and
attachments and must be protected by filesystem permissions.

Parameters below are under `telegram/` in `config/msg_config.yaml`:

| Parameter | Default | Meaning |
|---|---:|---|
| `outbox_path` | `~/.ros/robotnik_telegram/outbox.sqlite3` | SQLite file; use a different path per node. |
| `queue_max_len` | 1000 | Maximum pending requests. |
| `batch_size` | 10 | Maximum consecutive API attempts, including failures. |
| `batch_interval` | 60 | Seconds of pause after each batch. |
| `time_between_messages` | 5 | Minimum seconds between individual API attempts, including files. |
| `retry_interval` | 60 | Minimum seconds before retrying a failed operation; Telegram's `retry_after` is also respected. |
| `timeout` | 10 | HTTP request timeout in seconds. |

`~queue_size` publishes the number of pending requests. Rate-limit state is
persisted and uses wall-clock time. Telegram may accept an operation just before
a connection failure or process crash, in which case it can be sent twice.
Permanent failures are retried until expiry; one failed operation delays later
ones. Select rate limits appropriate to your bot and Telegram's current limits.
