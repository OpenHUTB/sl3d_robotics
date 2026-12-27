function dataFolder = exampleHelperDownloadData(dataComponent,dataFilename, options)
    %EXAMPLEHELPERDOWNLOADDATA Download zipped data for an example and
    %unzip it into the folder of choice
    %   dataComponent: Support file component of the zip to be downloaded
    %   dataFilename: Filename of the zip to be downloaded
    %   options: Name-value pair for "DataFolder" to be used in case the 
    %       unzipped first file's folder is current working directory

    arguments
        dataComponent
        dataFilename
        options.DataFolder = []
    end

    % Get filepath to downloaded zip file
    dataZip = matlab.internal.examples.downloadSupportFile(dataComponent,dataFilename);
    
    % Unzip downloaded file into the current working directory
    dataFilePaths = unzip(dataZip);
    
    % Get folder name where the zip file was unzipped
    [dataFolder,~,~] = fileparts(dataFilePaths{1});
    
    % Use the options.DataFolder if the dataFolder local variable is empty (when
    % the first file is in the current working directory)
    if isempty(dataFolder) & ~isempty(options.DataFolder)
        dataFolder = options.DataFolder;
    end
end

