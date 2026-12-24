std_msgs/Header header
uint32 sample_rate
bool last           # true on the final chunk of an utterance (push to talk release)
int16[] samples     # mono PCM
